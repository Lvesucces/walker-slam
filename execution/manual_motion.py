"""Single-owner controller; deployed on Jetson for manual and navigation tasks."""
from collections import OrderedDict, deque
import copy
import hmac
import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import threading
import time
import uuid
from motion_worker import CONTROL_TTL, DEFAULT_WALK_MODE, normalize_walk_mode, validate_command, YAW_LEASE

ROOT = Path(__file__).resolve().parent
ACTIVE = {'starting', 'walking', 'stopping'}


def request_id(value):
    if not isinstance(value, str) or str(uuid.UUID(value)) != value:
        raise ValueError('请求编号无效。')
    return value


class RemoteRunner:
    def __init__(self, root=ROOT):
        self.root = Path(root)

    def command(self, action, speed=None, walk_mode=DEFAULT_WALK_MODE):
        walk_mode = normalize_walk_mode(walk_mode)
        worker = (self.root / 'motion_worker.py').read_text()
        source = (('WORKER_SOURCE = ' + repr(worker) + '\n') +
                  (self.root / 'motion_session.py').read_text()).encode().hex()
        program = "exec(compile(bytes.fromhex('%s'), 'walker_web_motion', 'exec'))" % source
        ros = ('source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2ws/install/setup.bash; '
               'export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp '
               'FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/data/param/dds_profile.xml PYTHONDONTWRITEBYTECODE=1; ')
        command = (ros if action in ('run','navigation') else '') + 'exec python3 -u -B -c ' + shlex.quote(program) + ' ' + action
        if speed is not None:
            command += ' ' + shlex.quote(str(speed))
        if action in ('run', 'navigation') and walk_mode != DEFAULT_WALK_MODE:
            command += ' ' + shlex.quote(walk_mode)
        return ['/usr/bin/ssh', '-T', '-S', str(self.root / '.runtime/x86-227.sock'),
                '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=4', '-o', 'ControlMaster=no', '-o', 'ClearAllForwardings=yes',
                '-o', 'ServerAliveInterval=2', '-o', 'ServerAliveCountMax=2',
                '-o', 'StrictHostKeyChecking=yes', '-o', 'UserKnownHostsFile=' + str(
                    self.root / '.runtime/sdk-standing-20261111/x86-227-known-hosts'),
                'ubuntu@192.168.31.227', 'bash -c ' + shlex.quote(command)]

    def check(self):
        result = subprocess.run(self.command('check'), stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=7)
        if not result.stdout.strip():
            raise RuntimeError('运控板未连接，请先运行“运控板227只读连接.command”登录。')
        return json.loads(result.stdout.strip().splitlines()[-1])

    def start(self, speed, walk_mode=DEFAULT_WALK_MODE):
        return subprocess.Popen(self.command('run', speed, walk_mode=walk_mode), stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)

    def start_navigation(self, speed, walk_mode=DEFAULT_WALK_MODE):
        return subprocess.Popen(self.command('navigation', speed, walk_mode=walk_mode), stdin=subprocess.PIPE,
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)


class ManualMotionController:
    def __init__(self, runner=None, lease_seconds=3.0):
        self.runner = runner or RemoteRunner()
        self.lease_seconds = lease_seconds
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.process = None
        self.worker = None
        self.poller = None
        self.checked = -math.inf
        self.heartbeat = -math.inf
        self.ready = False
        self.connected = False
        self.history = OrderedDict()
        self.cancelled = set()
        self.logs = deque(maxlen=30)
        self.command_frame = None
        self.command_time = -math.inf
        self.revoked_seq = -1
        self.remote_seq = 0
        self.owner_token = None
        self.remote_offset=None
        self.state = dict(phase='idle', session_id=None, speed=.05, walk_mode=DEFAULT_WALK_MODE,
                          stop_confirmed=False, message='正在检查运控板连接。')

    def snapshot(self):
        with self.lock:
            active = self.process is not None
            fresh = time.monotonic() - self.checked < 12
            return copy.deepcopy({**self.state, 'active': active,
                'connected': self.connected and (active or fresh),
                'can_start': not self.closed.is_set() and not active and self.ready and fresh,
                'logs': list(self.logs), 'host': getattr(self.runner,'host','192.168.31.227'), 'script': '/home/ubuntu/walker_nav/manual_walk.py'})

    def refresh(self):
        with self.lock:
            if self.process is not None or self.closed.is_set():
                return
        try:
            result = self.runner.check()
            ready, message, connected = result.get('ready') is True, result.get('message', ''), True
        except Exception as exc:
            ready, message, connected = False, str(exc), False
        with self.lock:
            self.checked = time.monotonic()
            self.ready, self.connected = ready, connected
            if not self.process and self.state['phase'] == 'idle':
                self.state['message'] = message
            self.state['connection_message'] = message

    def start_polling(self):
        if self.poller is not None:
            return
        def poll():
            while not self.closed.is_set():
                self.refresh()
                self.closed.wait(4)
        self.poller = threading.Thread(target=poll, daemon=True, name='manual-motion-check')
        self.poller.start()

    def _send(self, action, **fields):
        if self.process is None:
            return
        try:
            packet = (json.dumps({'action': action, **fields}) + '\n').encode()
            if os.write(self.process.stdin.fileno(), packet) != len(packet):
                raise OSError('partial control write')
        except (OSError, ValueError):
            self.state.update(phase='stopping', message='连接中断，停止结果待确认；请现场确认停稳。')

    def _command(self, advance=True):
        if advance:
            self.remote_seq += 1
        self._send('command', seq=self.remote_seq, **self.state['command'])

    def _expire_steering(self):
        if self.state.get('mode')=='navigation':return
        if self.state.get('command', {}).get('wz') and time.monotonic() - self.command_time >= YAW_LEASE:
            self.revoked_seq = self.state['command_seq']
            self.state['command']['wz'] = 0.
            self.state['steering_expired'] = True
            self._command()

    def _stop(self, message):
        if self.process is not None and self.state['phase'] != 'stopping':
            self.state.update(phase='stopping', message=message)
            self._send('stop')

    def start_navigation(self, key, owner_token, walk_mode=DEFAULT_WALK_MODE):
        params = {'vx': .05, 'owner_token': owner_token}
        mode = normalize_walk_mode(walk_mode)
        if mode != DEFAULT_WALK_MODE:
            params['walk_mode'] = mode
        return self.call('start', key, params, navigation=True)

    def navigation_command(self,key,owner_token,seq,vx,wz,valid_until):
        with self.lock:
            self._verify_owner(owner_token)
            if key!=self.state['session_id'] or self.state.get('mode')!='navigation' or self.state['phase'] not in ('starting','walking'):
                raise ValueError('导航运动会话已撤销')
            if self.remote_offset is None or not self.state.get('control_ready'):return False
            if valid_until is None:
                if (vx, wz) != (0., 0.):raise ValueError('等待新建议时只能发送零速')
                self._send('hold',seq=seq)
            else:
                now=time.monotonic()
                if type(valid_until) not in (int,float) or not math.isfinite(valid_until) or valid_until>now+CONTROL_TTL:raise ValueError('导航控制有效期无效')
                if valid_until<=now+.01:return False  # The wire deadline already reserves these 10 ms.
                self._send('command',seq=seq,vx=vx,wz=wz,deadline=valid_until+self.remote_offset-.01)
            if self.state['phase']=='stopping':raise RuntimeError('向运控板写入控制帧失败')
            self.state.update(command={'vx':vx,'wz':wz},command_seq=seq)
            return True

    def call(self, action, key, parameters, *, navigation=False):
        request_id(key)
        if not isinstance(parameters, dict):
            raise ValueError('参数必须是对象。')
        with self.lock:
            if action == 'start':
                core = set(parameters) - {'walk_mode'}
                if core not in ({'speed','owner_token'}, {'vx','owner_token'}):
                    raise ValueError('启动需要 vx 和页面控制凭证，请更新到新版扩展。')
                owner_token = request_id(parameters['owner_token'])
                walk_mode = normalize_walk_mode(parameters.get('walk_mode', DEFAULT_WALK_MODE))
                speed = parameters.get('vx', parameters.get('speed'))
                validate_command(dict(action='command', seq=1, vx=speed, wz=0.))
                if 'speed' in parameters and speed <= 0:
                    raise ValueError('兼容参数 speed 必须为正值；后退使用 vx。')
                if key in self.history:
                    if self.history[key] != (speed, owner_token, navigation, walk_mode):
                        raise ValueError('同一请求编号不能更换速度、模式或页面控制凭证。')
                    return self.snapshot()
                if key in self.cancelled:
                    raise RuntimeError('该启动请求已被停止取消。')
                if not self.snapshot()['can_start']:
                    raise RuntimeError('会话运行中或运控板连接尚未确认，未启动。')
                starter = self.runner.start_navigation if navigation else self.runner.start
                process = starter(speed) if walk_mode == DEFAULT_WALK_MODE else starter(speed, walk_mode=walk_mode)
                os.set_blocking(process.stdin.fileno(), False)
                self.history[key] = (speed, owner_token, navigation, walk_mode)
                self.owner_token = owner_token
                self.process = process
                self.logs.clear()
                self.heartbeat = time.monotonic()
                self.command_frame = None
                self.command_time = -math.inf
                self.revoked_seq = -1
                self.remote_seq = 0
                self.remote_offset=None
                mode_label = '半身' if walk_mode == 'half' else '全身'
                self.state.update(phase='starting', session_id=key, speed=speed, walk_mode=walk_mode,
                    mode='navigation' if navigation else 'manual',
                    command={'vx':0. if navigation else speed,'wz':0.}, command_seq=0, steering_expired=False,
                    handshake_complete=False, control_ready=False, stop_confirmed=False,launched=None,
                    message=f'正在检查站立、ROS 控制权并启动{mode_label}行走。')
                self.worker = threading.Thread(target=self._run, args=(process,), daemon=True, name='manual-motion-session')
                self.worker.start()
            elif action == 'command':
                if self.state.get('mode')=='navigation':raise ValueError('导航执行占用中，手动速度不可覆盖；请先停止。')
                if set(parameters) != {'session_id','owner_token','seq','vx','wz'}:
                    raise ValueError('需要会话编号、页面控制凭证、序号、vx 和 wz。')
                target = request_id(parameters['session_id'])
                self._verify_owner(parameters['owner_token'])
                if target != self.state['session_id'] or self.process is None or self.state['phase'] != 'walking':
                    raise ValueError('当前会话不可更新速度。')
                frame = dict(action='command', seq=parameters['seq'], vx=parameters['vx'], wz=parameters['wz'])
                validate_command(frame)
                self._expire_steering()
                if frame['seq'] < self.state['command_seq']:
                    return self.snapshot()
                if frame['seq'] == self.state['command_seq'] and frame != self.command_frame:
                    raise ValueError('同一序号不能更换速度。')
                if frame['seq'] <= self.revoked_seq:
                    return self.snapshot()
                advance = frame['seq'] > self.state['command_seq']
                self.command_frame = frame
                self.command_time = time.monotonic()
                self.state.update(command={'vx':frame['vx'],'wz':frame['wz']},
                                  command_seq=frame['seq'], steering_expired=False)
                self._command(advance)
            elif action in ('heartbeat', 'stop'):
                expected = {'session_id','owner_token'} if action == 'heartbeat' else {'session_id'}
                if set(parameters) != expected:
                    raise ValueError('需要 session_id。')
                target = request_id(parameters['session_id'])
                if action == 'heartbeat':
                    self._verify_owner(parameters['owner_token'])
                    if target != self.state['session_id'] or self.process is None or self.state['phase'] == 'stopping':
                        raise ValueError('该页面没有可续期的手动行走会话。')
                    self.heartbeat = time.monotonic()
                else:
                    self.cancelled.add(target)
                    if target == self.state['session_id']:
                        self._stop('正在停止：由原脚本发送零速度并请求站立。')
            else:
                raise ValueError('未知手动行走操作。')
            return self.snapshot()

    def _verify_owner(self, value):
        token = request_id(value)
        if self.owner_token is None or not hmac.compare_digest(token, self.owner_token):
            raise ValueError('只有发起行走的页面可以续期或更新速度。')

    def _run(self, process):
        exited = threading.Event()
        confirmed_event = None

        def read():
            nonlocal confirmed_event
            try:
                for line in process.stdout:
                    try:
                        event = json.loads(line)
                        if not isinstance(event, dict):
                            continue
                    except ValueError:
                        with self.lock:
                            self.logs.append(line.strip()[-2000:])
                        continue
                    with self.lock:
                        kind = event.get('event')
                        if kind == 'ready':
                            if self.state.get('mode')=='navigation':
                                remote_time=event.get('monotonic')
                                if type(remote_time) not in (int,float) or not math.isfinite(remote_time):
                                    self._stop('运控板时效协议不匹配，取消启动。');continue
                                # Receipt gives a conservative lower bound on remote
                                # monotonic time, so queued commands cannot gain lifetime.
                                self.remote_offset=remote_time-time.monotonic()
                            if self.state['phase'] == 'starting' and not self.closed.is_set() and time.monotonic() - self.heartbeat < self.lease_seconds:
                                self._send('start', nonce=event['nonce'])
                                self.state['handshake_complete'] = True
                            else:
                                self._send('stop')
                        elif kind == 'control_ready':
                            if self.state.get('mode')=='navigation' and self.state['phase']=='starting' and self.state.get('handshake_complete'):
                                self.state['control_ready']=True
                        elif kind == 'walking' and self.state['phase'] != 'stopping':
                            self.state.update(phase='walking', message='短途导航执行中；速度由新鲜局部规划持续更新。' if self.state.get('mode')=='navigation' else '持续行走中；按住左右偏转，松开继续直行，点击“停止”结束。')
                        elif kind == 'log':
                            self.logs.append(str(event.get('message', ''))[-2000:])
                        elif kind == 'stopping':
                            self.state.update(phase='stopping', message='脚本正在退出：零速度 → 请求站立。')
                        elif kind in ('exit', 'rejected'):
                            confirmed_event = event
            finally:
                exited.set()

        reader = threading.Thread(target=read, daemon=True)
        reader.start()
        while not exited.wait(.2):
            with self.lock:
                if self.closed.is_set() or time.monotonic() - self.heartbeat >= self.lease_seconds:
                    self._stop('任务续期已中断，正在请求脚本停止。')
                elif self.state['phase'] in ('starting', 'walking'):
                    # Before the nonce handshake only a stop may be sent.
                    if self.state.get('handshake_complete'):
                        self._expire_steering()
                        self._send('heartbeat')
        process.wait()
        process.stdin.close()
        process.stdout.close()
        with self.lock:
            event = confirmed_event or {}
            confirmed = event.get('stop_confirmed') is True
            phase = 'stopped' if confirmed or event.get('launched') is False else 'failed' if event.get('event') == 'rejected' else 'unknown'
            message = ('脚本已收到站立反馈，请现场确认停稳。' if confirmed else
                       '已取消，本次未启动运动脚本。' if event.get('launched') is False else
                       event.get('message') or '脚本已退出，未确认停稳；请现场检查，必要时使用遥控器停止。')
            self.state.update(phase=phase, stop_confirmed=confirmed, message=message, handshake_complete=False,control_ready=False,
                              launched=event.get('launched'))
            self.process = None
            self.checked = -math.inf
            self.ready = False
        self.refresh()

    def close(self):
        self.closed.set()
        with self.lock:
            self._stop('执行服务正在关闭，正在请求脚本停止。')
        if self.worker is not None:
            self.worker.join(timeout=8)
