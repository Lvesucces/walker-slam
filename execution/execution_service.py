#!/usr/bin/env python3
"""Jetson-owned execution. No ROS on Mac; no motion on daemon startup."""
import argparse
import fcntl
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import socketserver
import threading
import time

from execution_rpc import MAX_WIRE, encode, uuid_value, validate
from manual_motion import ManualMotionController, RemoteRunner
from motion_worker import CONTROL_TTL
from navigation_execution import NavigationExecution, ProposalUnavailable, finite

ROBOT_ROOT = Path('/mnt/walker-slam')
SOCKET_NAME = 'execution.sock'


class DirectMotionRunner(RemoteRunner):
    """The same pinned vendor adapter, reached over the robot's wired LAN."""
    host = '192.168.41.1'

    def __init__(self, root, credentials):
        super().__init__(root)
        self.credentials = Path(credentials)

    def command(self, action, speed=None, walk_mode='full'):
        # Reuse only the fixed ROS/adapter program, never the Mac SSH transport.
        program = super().command(action, speed, walk_mode=walk_mode)[-1]
        return ['/usr/bin/ssh', '-T', '-F', '/dev/null',
            '-i', str(self.credentials / 'id_ed25519'),
            '-o', 'IdentitiesOnly=yes', '-o', 'IdentityAgent=none',
            '-o', 'ProxyCommand=none', '-o', 'BatchMode=yes',
            '-o', 'ControlMaster=no', '-o', 'ConnectTimeout=3',
            '-o', 'ClearAllForwardings=yes', '-o', 'ServerAliveInterval=1',
            '-o', 'ServerAliveCountMax=2', '-o', 'StrictHostKeyChecking=yes',
            '-o', 'UserKnownHostsFile=' + str(self.credentials / 'known_hosts'),
            'ubuntu@' + self.host, program]

    def check(self):
        if not all((self.credentials / name).is_file() for name in ('id_ed25519','known_hosts')):
            return {'ready':False, 'message':'尚未配置 Jetson → 运控板内网专用 SSH 登录；未启动运动。'}
        try: return super().check()
        except (OSError,RuntimeError,ValueError) as exc:
            raise RuntimeError('Jetson → 192.168.41.1 运控连接未就绪。') from exc


class LocalProposalFeed:
    def __init__(self, root=ROBOT_ROOT, *, reader=None, monotonic=time.monotonic, wall=time.time):
        self.root=Path(root); self.reader=reader; self.monotonic=monotonic; self.wall=wall

    def read(self):
        if self.reader is None:
            spec=importlib.util.spec_from_file_location('walker_execution_local_feed', self.root/'scripts/navigation_feed.py')
            module=importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
            # A producer can replace the file between starting the read and opening it.
            # The production reader timestamps after loading the sample and localization.
            self.reader=lambda root, now: module.read_sample(root, preview_candidate=True)
        started=self.monotonic(); stamp=self.wall()
        try: sample=self.reader(self.root, now=stamp)
        except (OSError,ValueError,KeyError,TypeError) as exc: raise ProposalUnavailable(str(exc)) from exc
        received=self.monotonic(); elapsed=received-started
        valid_for=sample.get('valid_for',0.)
        if not finite(valid_for) or not 0<=valid_for<=CONTROL_TTL or not finite(elapsed) or elapsed<0:
            raise ProposalUnavailable('本机导航建议有效期或时钟无效')
        heartbeat_until=sample.get('navigation_heartbeat_until')
        if heartbeat_until is not None or elapsed>.1:
            if not finite(heartbeat_until) or stamp+elapsed>heartbeat_until:
                raise ProposalUnavailable('导航状态已中断，无法核验当前位姿与点云')
        if elapsed>.1:
            if sample.get('valid') is not True and sample.get('proposal_expired') is not True:
                raise ProposalUnavailable(sample.get('reason') or '导航数据无效且读取延迟过大')
            sample=dict(sample,valid=False,valid_for=0.,sample_stale=True,proposal_expired=True,
                        arrived=False,reason='读取延迟超过 100 ms，等待新的速度建议')
            sample.pop('control',None)
            valid_for=0.
        # Starting monotonic time, not receipt time: disk reads never renew a command.
        sample['_clock_upper']=stamp+elapsed; sample['_clock_received']=received
        return sample, started+valid_for-.002

    def close(self): pass


class RobotExecutionService:
    def __init__(self, manual, execution, journal):
        self.manual=manual; self.execution=execution; self.journal=Path(journal)
        self.lock=threading.RLock()
        self.records=json.loads(self.journal.read_text()) if self.journal.exists() else {}
        if not isinstance(self.records,dict): raise ValueError('执行请求记录损坏，拒绝启动服务')
        self.current=set()
        self.recovery={key:record for key,record in self.records.items()
                       if record.get('digest') and not record.get('resolved')}
        self.journal_error=None

    def snapshot(self):
        with self.lock:
            motion=self.manual.snapshot(); execution=self.execution.snapshot()
            self._record_terminal(motion)
            if self.recovery:
                key=list(self.recovery)[-1]
                info=dict(session_ids=sorted(self.recovery),can_clear=motion.get('can_start') is True)
                message='上次运动任务的停止结果未确认；请现场确认停稳。服务重启不会恢复任务。'
                # active=True means potentially active here; a missing process handle
                # cannot prove a former remote worker has stopped.
                motion.update(phase='unknown',active=True,activity_known=False,can_start=False,
                    stop_confirmed=False,session_id=key,recovery=info,message=message)
                execution.update(phase='unconfirmed',active=True,activity_known=False,can_start=False,
                    stop_confirmed=False,session_id=key,recovery=info,message=message,readiness=message,
                    command=None,motion=motion)
            if self.journal_error:
                for view in (motion,execution):
                    view.update(can_start=False,message='执行记录写入失败：'+self.journal_error)
            return {'manual':motion, 'execution':execution, 'api_version':2, 'native_nav2':True}

    def _record_terminal(self, motion):
        key=motion.get('session_id')
        if key not in self.current or motion.get('active') or self.records[key].get('resolved'): return
        if motion.get('stop_confirmed') is True or motion.get('launched') is False:
            self.records[key].update(resolved=True,terminal_at=time.time(),stop_confirmed=motion.get('stop_confirmed') is True)
            try: self._save()
            except OSError as exc: self.journal_error=str(exc)
        else:
            self.recovery[key]=self.records[key]

    def _save(self):
        self.journal.parent.mkdir(parents=True,exist_ok=True)
        tmp=self.journal.with_suffix('.tmp')
        with open(tmp,'w',encoding='utf-8') as stream:
            os.chmod(tmp,0o600)
            json.dump(self.records,stream,ensure_ascii=False,allow_nan=False)
            stream.flush(); os.fsync(stream.fileno())
        os.replace(tmp,self.journal)
        directory=os.open(str(self.journal.parent),os.O_RDONLY)
        try: os.fsync(directory)
        finally: os.close(directory)
        self.journal_error=None

    def call(self, kind, action, key, parameters):
        validate(kind,action,key,parameters)
        target=self.execution if kind=='execution' else self.manual
        with self.lock:
            self._record_terminal(self.manual.snapshot())
            if action=='start':
                if self.recovery or self.journal_error: raise RuntimeError('上次运动结果未确认或记录不可写，请先处理异常任务')
                digest=hashlib.sha256(json.dumps([kind,parameters],sort_keys=True,allow_nan=False).encode()).hexdigest()
                previous=self.records.get(key)
                if previous is not None:
                    if previous.get('cancelled'): raise RuntimeError('该任务已取消，不会启动或重放')
                    if previous.get('digest')!=digest: raise ValueError('同一任务编号不可更换操作或目标')
                    if key not in self.current: raise RuntimeError('该任务已尝试或服务已重启，不会重放；请重新核对状态')
                    return target.snapshot()
                # Persist before any child spawn. Losing a reply/restarting must not replay a start.
                self.records[key]={'digest':digest,'kind':kind,'attempted_at':time.time()}
                self._save()
                try: result=target.call(action,key,parameters)
                except (ValueError,RuntimeError):
                    if self.manual.snapshot().get('session_id')!=key:
                        # The controller never took ownership; no nonce handshake occurred.
                        self.records[key].update(resolved=True,rejected=True)
                        self._save()
                    raise
                self.current.add(key)
                return result
            if action=='recover':
                if set(parameters['session_ids'])!=set(self.recovery) or not self.recovery:
                    raise ValueError('异常任务已变化，请重新读取')
                if not self.manual.snapshot().get('can_start'):
                    raise RuntimeError('需先确认运控连接可用且没有活动运动脚本')
                for session in self.recovery:
                    self.records[session].update(resolved=True,acknowledged_stopped=True,terminal_at=time.time())
                self._save()
                self.recovery.clear()
                return self.snapshot()[kind]
            if action=='stop':
                session=parameters['session_id']
                self.records.setdefault(session,{})['cancelled']=True
                # Even a full disk must not prevent delivery of the stop itself.
                try: self._save()
                finally: result=target.call(action,key,parameters)
                return result
            return target.call(action,key,parameters)

    def dispatch(self, request):
        nonce=request.get('nonce') if isinstance(request,dict) else None
        try:
            uuid_value(nonce)
            if request.get('action')=='snapshot' and set(request)=={'nonce','action'}:
                pass
            else:
                if set(request)!={'nonce','kind','action','request_id','parameters'}: raise ValueError('执行消息字段无效')
                self.call(request['kind'],request['action'],request['request_id'],request['parameters'])
            return {'nonce':nonce,'ok':True,'state':self.snapshot()}
        except (OSError,ValueError,TypeError,KeyError,RuntimeError) as exc:
            return {'nonce':nonce,'ok':False,'error':str(exc),
                    'code':'invalid' if isinstance(exc,(ValueError,TypeError,KeyError)) else 'blocked'}

    def close(self):
        self.execution.close(); self.manual.close()
        with self.lock: self._record_terminal(self.manual.snapshot())


def make_server(path, service):
    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            self.connection.settimeout(2.)
            try:
                line=self.rfile.readline(4097)
                if len(line)>4096 or not line.endswith(b'\n'): return
                self.wfile.write(encode(service.dispatch(json.loads(line))))
            except (OSError,ValueError): return
    class Server(socketserver.ThreadingUnixStreamServer):
        daemon_threads=True
    server=Server(str(path),Handler)
    os.chmod(path,0o600)
    return server


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--root',type=Path,default=ROBOT_ROOT)
    args=parser.parse_args(); runtime=args.root/'.runtime/execution'; runtime.mkdir(parents=True,exist_ok=True)
    os.chmod(runtime,0o700)
    with open(runtime/'daemon.lock','a') as lock:
        try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError: return 0
        socket_path=runtime/SOCKET_NAME; socket_path.unlink(missing_ok=True)
        manual=ManualMotionController(DirectMotionRunner(Path(__file__).resolve().parent,args.root/'.runtime/motion-link'))
        import sys
        sys.path.insert(0, str(args.root/'src/walker_navigation'))
        from walker_navigation.native_session import ExecutionLease
        lease = ExecutionLease(args.root/'.runtime')
        lease.clear()
        execution=NavigationExecution(manual,None,autonomous=True,feed_factory=lambda:LocalProposalFeed(args.root),native_lease=lease)
        service=RobotExecutionService(manual,execution,runtime/'requests.json')
        server=make_server(socket_path,service)
        def stop(*_): threading.Thread(target=server.shutdown,daemon=True).start()
        for name in (signal.SIGINT,signal.SIGTERM): signal.signal(name,stop)
        try:
            manual.start_polling(); execution.start_polling()
            server.serve_forever(poll_interval=.1)
        finally:
            service.close(); server.server_close(); socket_path.unlink(missing_ok=True)
    return 0


if __name__=='__main__': raise SystemExit(main())
