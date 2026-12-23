"""Supervised route execution. Production ownership resides on the Jetson."""
import copy
import hmac
import json
import math
import os
from pathlib import Path
import select
import shlex
import subprocess
import sys
import threading
import time
import uuid

from manual_motion import request_id
from motion_worker import CONTROL_TTL, DEFAULT_WALK_MODE, STANDING_CHECK_TIMEOUT, normalize_walk_mode

# Execution approval is specific to the verified 0.75 m cylinder profile (standard standing prior_z -1.7252 m, diff_drive, min_turning_radius 0.75 m, motion 0.25 m/s, 0.35 rad/s, window 12 m, goal tol 0.20 m / 0.50 rad).
PROFILE='07fdcbd33443a14cf1fec1f728fa65ac748294025b2ef6f5e1ab1253a06fb3af'
IDENTITY=('nav_session_id','session_id','generation','base_map_id','base_fingerprint',
          'nav_revision','content_hash','profile_hash','goal_id','command_id','producer_id')
STARTUP_TIMEOUT = STANDING_CHECK_TIMEOUT + 3.
# The wire deadline already subtracts 10 ms; leave time for the first write.
FIRST_COMMAND_MIN_REMAINING = .02


def finite(v):return type(v) in (int,float) and math.isfinite(v)
def wrap(v):return math.atan2(math.sin(v),math.cos(v))


def configured_limits(sample=None):
    if isinstance(sample,dict) and isinstance(sample.get('limits'),dict):
        limits=sample['limits']
        if finite(limits.get('speed_m_s')) and finite(limits.get('yaw_rad_s')):
            return dict(speed_m_s=limits['speed_m_s'],yaw_rad_s=limits['yaw_rad_s'],
                        route_m=None,travel_m=None,duration_s=None)
    here=Path(__file__).resolve().parent
    for candidate in (here.parent/'config/navigation.json', here/'robot/config/navigation.json'):
        try:
            motion=json.loads(candidate.read_text()).get('motion')
            if isinstance(motion,dict) and finite(motion.get('max_speed')) and finite(motion.get('max_yaw_rate')):
                return dict(speed_m_s=motion['max_speed'],yaw_rad_s=motion['max_yaw_rate'],
                            route_m=None,travel_m=None,duration_s=None)
        except (OSError,ValueError,TypeError):
            continue
    return dict(speed_m_s=None,yaw_rad_s=None,route_m=None,travel_m=None,duration_s=None)


def configured_goal_tolerances():
    here=Path(__file__).resolve().parent
    for candidate in (here.parent/'config/navigation.json', here/'robot/config/navigation.json'):
        try:
            motion=json.loads(candidate.read_text()).get('motion')
            if isinstance(motion,dict) and finite(motion.get('goal_position_tolerance')) and finite(motion.get('goal_yaw_tolerance')):
                return float(motion['goal_position_tolerance']), float(motion['goal_yaw_tolerance'])
        except (OSError,ValueError,TypeError):
            continue
    return .20, .50


def velocity(control):
    if not isinstance(control,list) or len(control)!=2 or not all(finite(v) for v in control):raise ValueError('局部速度无效')
    vx,wz=control
    if vx<0:raise ValueError('局部速度不满足前进模型')
    if vx<=1e-6:
        if abs(wz)>.50:raise ValueError('原地转向角速度超出安全上限')
        return dict(vx=0.,vy=0.,wz=float(wz))
    # Vendor base_link -> navigation reference. Live TF and the active
    # cylinder profile reproduce this transform (2026-11-23).
    theta=-.00004272637;rx=.0114461334;ry=.00746626788
    forward=math.cos(theta)*vx+wz*ry
    if forward<0:raise ValueError('参考点换算后前进速度为负')
    return dict(vx=forward,vy=0.,wz=wz)


def valid_pose(p):
    return isinstance(p,list) and len(p)==3 and all(finite(v) for v in p)


class Trial:
    def __init__(self,sample,now):
        self.binding={k:sample.get(k) for k in IDENTITY};self.goal=copy.deepcopy(sample.get('goal'))
        self.validate(sample)
        self.started=now;self.last_time=now;self.last_pose=list(sample['pose']);self.anchor=list(self.last_pose)
        self.last_odom_pose=list(sample['odom_pose']) if valid_pose(sample.get('odom_pose')) else None
        self.last_map_to_odom=list(sample['map_to_odom']) if valid_pose(sample.get('map_to_odom')) else None
        self.last_epoch=sample['state_epoch']
        self.last_pose_report=sample.get('generated_at')
        self.travel=0.;self.used_samples=set();self.seq=0
        self.holding=False

    def mark_seen(self,sample_id):
        if isinstance(sample_id,str) and sample_id:
            self.used_samples.add(sample_id)

    def validate(self,s,*,require_control=True):
        if require_control and s.get('valid') is not True:raise ValueError(s.get('reason') or '当前没有新鲜且有效的局部速度')
        if type(s.get('state_epoch')) is not int or s['state_epoch']<0 or not isinstance(s.get('producer_id'),str) or not s['producer_id']:raise ValueError('导航撤销版本缺失')
        if s.get('schema')!=1 or s.get('profile_hash')!=PROFILE:raise ValueError('标定版本未经过执行参考点核验')
        if not valid_pose(s.get('pose')):raise ValueError('当前位置无效')
        goal=s.get('goal')
        if not isinstance(goal,dict) or set(goal)!={'x','y','yaw'} or not all(finite(v) for v in goal.values()):raise ValueError('目标无效')
        length = s.get('path_length')
        if length is not None and (not finite(length) or length < 0):
            raise ValueError('路线长度无效')
        if require_control:
            v = velocity(s.get('control'))
            in_place = v['vx'] <= 1e-6 and abs(v['wz']) > 1e-6
            if not length and not in_place:raise ValueError('尚无有效全局路线')

    def wait_for_speed(self, preparing, sample_id=None):
        self.mark_seen(sample_id)
        if preparing or self.holding:
            return dict(kind='wait')
        self.holding = True
        self.seq += 1
        return dict(kind='hold', seq=self.seq)

    def step(self,s,now,valid_until,*,preparing=False,worker_ready=True):
        def stop(reason,outcome='blocked'):return dict(kind='stop',reason=reason,outcome=outcome)
        if any(s.get(k)!=v for k,v in self.binding.items()) or s.get('goal')!=self.goal:return stop('地图、目标、定位会话或标定已改变')
        if type(s.get('state_epoch')) is not int or s['state_epoch']<0:return stop('导航撤销版本缺失')
        if preparing and not worker_ready and now-self.started>=STARTUP_TIMEOUT:return stop('运控准备超时，尚未发送导航速度')
        state = s.get('state')
        waiting = s.get('valid') is False and s.get('proposal_expired') is True
        if preparing and 'proposal_expired' not in s:  # Older feeds before the explicit timing flag.
            waiting = s.get('valid') is False and (
                state in ('preview_stale', 'planning', 'goal_ready', 'path_ready') or (state == 'preview_ready' and s.get('reason') in (
                    '局部控制或本轮感知数据已过期', '局部控制已过期，等待新一轮规划')))
        if state in ('preview_blocked', 'no_route', 'error', 'motion_model_mismatch', 'waiting_localization', 'geometry_unconfigured') or (state == 'paused_stale' and not waiting):
            return stop(s.get('reason') or '导航状态已阻断')
        if not finite(valid_until) or valid_until>now+CONTROL_TTL:return stop('局部控制建议有效期无效')
        if s.get('sample_stale') and not waiting:return stop(s.get('reason') or '导航状态已失效')
        pose=s.get('pose')
        if not valid_pose(pose):return stop('实测位姿无效')
        # Rereading a file cannot advance the observation clock. Even a late
        # record can reveal a pose jump while the worker is holding zero.
        report=s.get('generated_at')
        if report is not None and not finite(report):return stop('导航状态时间无效')
        dt=report-self.last_pose_report if finite(report) and finite(self.last_pose_report) else now-self.last_time
        limits=configured_limits(s)
        max_v=limits['speed_m_s'] if finite(limits.get('speed_m_s')) else 0.
        max_w=limits['yaw_rad_s'] if finite(limits.get('yaw_rad_s')) else 0.
        stride_v=max(max_v,1.0);stride_w=max(max_w,1.0)
        odom_pose=s.get('odom_pose');map_to_odom=s.get('map_to_odom')
        if dt<0:return stop('实测位姿跳变，已撤销执行')
        if valid_pose(odom_pose) and self.last_odom_pose is not None:
            odom_delta=math.dist(odom_pose[:2],self.last_odom_pose[:2])
            odom_dyaw=abs(wrap(odom_pose[2]-self.last_odom_pose[2]))
            if odom_delta>.30+stride_v*dt or odom_dyaw>.35+stride_w*dt:
                return stop('实测位姿跳变，已撤销执行')
            if valid_pose(map_to_odom) and self.last_map_to_odom is not None:
                loc_delta=math.dist(map_to_odom[:2],self.last_map_to_odom[:2])
                loc_dyaw=abs(wrap(map_to_odom[2]-self.last_map_to_odom[2]))
                if loc_delta>.40 or loc_dyaw>.35:
                    return stop('定位修正幅度过大，已撤销执行')
        else:
            delta=math.dist(pose[:2],self.last_pose[:2])
            if delta>.30+stride_v*dt or abs(wrap(pose[2]-self.last_pose[2]))>.35+stride_w*dt:
                return stop('实测位姿跳变，已撤销执行')
        self.last_time=now;self.last_pose_report=report;self.last_pose=list(pose)
        if valid_pose(odom_pose):self.last_odom_pose=list(odom_pose)
        if valid_pose(map_to_odom):self.last_map_to_odom=list(map_to_odom)
        if math.dist(pose[:2],self.anchor[:2])>=.02:
            self.travel+=math.dist(pose[:2],self.anchor[:2]);self.anchor=list(pose)
        if not s.get('sample_stale'):
            pos_tol, yaw_tol = configured_goal_tolerances()
            if math.dist(pose[:2],[self.goal['x'],self.goal['y']])<=pos_tol and abs(wrap(pose[2]-self.goal['yaw']))<=yaw_tol:
                return stop('实测位置与朝向已到终点容差内','arrived')
            if s.get('arrived') is True:
                return stop('到点状态与实测位姿不一致')
        # Epoch bumps represent replanning revisions inside the same mission.
        # Older epochs cannot execute; newer epochs keep the mission alive.
        if s['state_epoch']<self.last_epoch:
            return self.wait_for_speed(preparing, s.get('sample_id'))
        if s['state_epoch']>self.last_epoch:
            self.last_epoch=s['state_epoch']
        try:self.validate(s,require_control=not waiting)
        except ValueError as exc:return stop(str(exc))
        if waiting or valid_until<=now or (preparing and valid_until<=now+FIRST_COMMAND_MIN_REMAINING):
            return self.wait_for_speed(preparing, s.get('sample_id'))
        if not isinstance(s.get('sample_id'),str) or not s['sample_id']:return stop('控制建议编号缺失')
        if not worker_ready:
            # Never reuse a pre-start or mid-self-check velocity as the first
            # execution command; wait for a newly computed post-ready sample.
            self.mark_seen(s['sample_id'])
            return dict(kind='wait')
        if s.get('backend') == 'nav2' and s['control'] == [0., 0.]:
            return self.wait_for_speed(preparing, s['sample_id'])
        if s['sample_id'] in self.used_samples:return dict(kind='wait')
        self.used_samples.add(s['sample_id']);self.seq+=1
        return dict(kind='command',seq=self.seq,valid_until=valid_until,**velocity(s['control']))


class ProposalUnavailable(ValueError):
    """A complete, matching response that cannot currently authorize control."""


class ProposalFeed:
    def __init__(self,runner):self.runner=runner;self.process=None;self.buffer=b''

    def read(self):
        if self.process is None:
            script='export http_proxy=http://127.0.0.1:17890 https_proxy=http://127.0.0.1:17890; exec python3 -u -B /mnt/walker-slam/scripts/navigation_feed.py'
            self.process=subprocess.Popen(self.runner.base_command()+[self.runner.alias,'bash -c '+shlex.quote(script)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL)
            os.set_blocking(self.process.stdin.fileno(),False);os.set_blocking(self.process.stdout.fileno(),False)
        nonce=str(uuid.uuid4());started=time.monotonic()
        wire=(json.dumps({'nonce':nonce})+'\n').encode()
        if os.write(self.process.stdin.fileno(),wire)!=len(wire):raise RuntimeError('读取通道拥塞')
        deadline=started+.3
        while b'\n' not in self.buffer:
            if not select.select([self.process.stdout],[],[],max(0,deadline-time.monotonic()))[0]:raise TimeoutError('导航建议读取超时')
            chunk=os.read(self.process.stdout.fileno(),16384)
            if not chunk or len(self.buffer)+len(chunk)>32768:raise RuntimeError('导航读取连接已中断')
            self.buffer+=chunk
        line,self.buffer=self.buffer.split(b'\n',1);reply=json.loads(line);received=time.monotonic();elapsed=received-started
        if reply.get('nonce')!=nonce:raise ValueError('导航请求不匹配')
        if elapsed>.12:raise ProposalUnavailable('导航响应延迟过大')
        if 'error' in reply:raise ProposalUnavailable(reply['error'])
        sample=reply['sample'];valid_for=sample.get('valid_for',0)
        if not finite(valid_for) or not 0<=valid_for<=CONTROL_TTL:raise ValueError('导航有效期无效')
        if finite(sample.get('server_time')):
            sample['_clock_upper']=sample['server_time']+elapsed
            sample['_clock_received']=received
        # Subtract the FULL request RTT, conservatively including outbound time.
        return sample,received+valid_for-elapsed-.02

    def close(self):
        if self.process is not None:
            self.process.stdin.close()
            try:self.process.wait(timeout=.4)
            except subprocess.TimeoutExpired:self.process.terminate();self.process.wait(timeout=1)
            self.process.stdout.close();self.process=None;self.buffer=b''


class NavigationExecution:
    def __init__(self,manual,runner,now=time.monotonic,*,autonomous=False,feed_factory=None,native_lease=None):
        self.manual=manual;self.runner=runner;self.now=now;self.lock=threading.RLock();self.closed=threading.Event();self.thread=None
        self.autonomous=autonomous;self.feed_factory=feed_factory or (lambda:ProposalFeed(runner))
        self.sample=None;self.valid_until=-math.inf;self.received=-math.inf;self.trial=None;self.owner=None;self.heartbeat=-math.inf
        self.feed_error=None
        self.native_lease=native_lease
        self.worker_seen_ready=False
        self.cancelled=set();self.history={};self.state=dict(phase='idle',session_id=None,active=False,walk_mode=DEFAULT_WALK_MODE,message='等待新鲜规划建议；打开页面不会执行。')

    def snapshot(self):
        with self.lock:
            reason='等待导航建议';ready=False
            try:
                if self.feed_error:raise ValueError('导航读取中断：'+self.feed_error)
                if self.sample is None:raise ValueError('等待导航控制建议')
                now=self.now()
                if self.sample.get('backend') == 'nav2' and self.native_lease is None:
                    raise ValueError('Nav2 需要板端执行会话')
                Trial(self.sample,now)
                if not finite(self.valid_until) or not now<self.valid_until<=now+CONTROL_TTL:raise ValueError('局部控制已过有效期，等待新一轮规划')
                ready=self.manual.snapshot()['can_start'] and not self.state['active'] and not self.closed.is_set()
                reason='规划与定位正常，可以开始自检；执行前请确认开发者模式和现场通道。'
            except ValueError as exc:reason=str(exc)
            clock=None;s=self.sample or {};stamp=s.get('_clock_received')
            if not self.feed_error and finite(stamp) and finite(s.get('_clock_upper')) and 0<=self.now()-stamp<=.5:
                clock=s['_clock_upper']+self.now()-stamp
            return copy.deepcopy(dict(self.state,can_start=ready,readiness=reason,limits=configured_limits(self.sample),
                autonomous=self.autonomous,controller_host='jetson' if self.autonomous else 'legacy',
                robot_time_upper=clock,
                candidate={k:self.sample.get(k) for k in ('nav_session_id','goal_id','command_id','goal','path_length','coverage_sufficient')} if self.sample else None,
                motion=self.manual.snapshot()))

    def call(self,action,key,p):
        request_id(key)
        if not isinstance(p,dict):raise ValueError('参数无效')
        with self.lock:
            if action=='start':
                core = set(p) - {'walk_mode'}
                if core!={'nav_session_id','goal_id','command_id','owner_token','supervised_navigation'} or p['supervised_navigation'] is not True:raise ValueError('请在新版面板确认当前路线和现场监督条件')
                for name in ('nav_session_id','goal_id','command_id','owner_token'):request_id(p[name])
                walk_mode = normalize_walk_mode(p.get('walk_mode', DEFAULT_WALK_MODE))
                if key in self.cancelled:raise RuntimeError('该执行请求已被停止取消')
                if key in self.history:
                    if self.history[key]!=p:raise ValueError('同一请求不可更换目标、模式或页面')
                    return self.snapshot()
                if not self.snapshot()['can_start']:raise RuntimeError(self.snapshot()['readiness'])
                if any(p[k]!=self.sample.get(k) for k in ('nav_session_id','goal_id','command_id')):raise ValueError('网页目标已过期，请核对新目标')
                trial=Trial(self.sample,self.now())
                # Pre-start preview is display-only; the first executed velocity
                # must come from a fresh sample produced after standing self-check.
                trial.mark_seen(self.sample.get('sample_id'))
                if walk_mode == DEFAULT_WALK_MODE:
                    self.manual.start_navigation(key,p['owner_token'])
                else:
                    self.manual.start_navigation(key,p['owner_token'],walk_mode=walk_mode)
                self.trial=trial;self.owner=p['owner_token'];self.history[key]=copy.deepcopy(p);self.heartbeat=self.now()
                self.worker_seen_ready=False
                mode_label = '半身' if walk_mode == 'half' else '全身'
                self.state=dict(phase='starting',session_id=key,active=True,walk_mode=walk_mode,message=f'正在自检（{mode_label}行走）：等待运控完成站立和控制权检查。',command=None)
            elif action=='heartbeat':
                if set(p)!={'session_id','owner_token'}:raise ValueError('续期参数无效')
                request_id(p['session_id']);request_id(p['owner_token'])
                if not self.state['active'] or p['session_id']!=self.state['session_id'] or not self.owner or not hmac.compare_digest(p['owner_token'],self.owner):raise ValueError('该页面没有可续期的导航任务')
                self.heartbeat=self.now()
            elif action=='stop':
                if set(p)!={'session_id'}:raise ValueError('停止参数无效')
                target=request_id(p['session_id']);self.cancelled.add(target)
                if target==self.state['session_id']:self._stop('用户已停止本次执行','cancelled')
                # Also cancel a start whose HTTP request has not reached us yet.
                self.manual.call('stop',str(uuid.uuid4()),{'session_id':target})
            else:raise ValueError('未知导航执行操作')
            return self.snapshot()

    def _stop(self,reason,outcome='blocked'):
        if self.state['active']:
            if self.native_lease is not None:
                try: self.native_lease.clear()
                except OSError: pass  # The short lease also expires independently.
            self.manual.call('stop',str(uuid.uuid4()),{'session_id':self.state['session_id']})
            self.state.update(phase='stopping',active=False,message=reason,outcome=outcome,command=None)
            self.trial=None

    def update(self,sample,valid_until):
        with self.lock:
            self.feed_error=None
            self.sample=copy.deepcopy(sample);self.valid_until=valid_until;self.received=self.now()
            motion=self.manual.snapshot()
            if not self.state['active']:
                if self.state['phase']=='stopping' and not motion['active']:
                    clean_stop = motion.get('stop_confirmed') is True or (motion.get('launched') is False and motion.get('can_start') is True)
                    self.state.update(phase='finished' if clean_stop else 'unconfirmed',stop_confirmed=clean_stop)
                return
            if not motion['active'] or motion['session_id']!=self.state['session_id'] or motion['phase']=='stopping':
                self._stop('运控脚本已退出或停止，任务不会自动恢复');return
            if self.closed.is_set() or (not self.autonomous and self.now()-self.heartbeat>1.):self._stop('执行器关闭或页面续期中断，已撤销执行');return
            preparing=self.state['command'] is None
            control_ready=motion.get('control_ready') is True
            # Polling reads the proposal before observing the worker. Wait for
            # the next read after readiness so startup never flushes a buffer.
            worker_ready=control_ready and self.worker_seen_ready
            self.worker_seen_ready=control_ready
            if sample.get('backend') == 'nav2':
                if self.native_lease is None:
                    self._stop('Nav2 执行会话不可用')
                    return
                if control_ready:
                    try:
                        self.native_lease.renew(self.state['session_id'], self.trial.binding, time.time())
                    except OSError:
                        self._stop('无法更新本次 Nav2 执行会话')
                        return
                if sample.get('execution_id') != self.state['session_id']:
                    # A preview may qualify the start request, never a gait command.
                    sample=dict(sample,valid=False,arrived=False,proposal_expired=True)
                    valid_until=self.now()
            result=self.trial.step(sample,self.now(),valid_until,preparing=preparing,worker_ready=worker_ready)
            if result['kind']=='stop':self._stop(result['reason'],result['outcome']);return
            try:
                self.manual.call('heartbeat',str(uuid.uuid4()),{'session_id':self.state['session_id'],'owner_token':self.owner})
                if result['kind']=='command':
                    accepted=self.manual.navigation_command(self.state['session_id'],self.owner,result['seq'],result['vx'],result['wz'],valid_until)
                    if accepted:
                        self.trial.holding=False
                        self.state.update(command={k:result[k] for k in ('vx','wz')})
                    else:
                        result=self.trial.wait_for_speed(preparing)
                was_hold=getattr(self,'_in_hold',False)
                self._in_hold=result['kind']=='hold'
                if result['kind']=='hold' and not was_hold:
                    print(
                        f"[{time.strftime('%H:%M:%S', time.localtime())}] exec_hold "
                        f"state={sample.get('state')} reason={sample.get('reason')} "
                        f"stale={sample.get('sample_stale')} expired={sample.get('proposal_expired')} "
                        f"valid_for={sample.get('valid_for')} travel={self.trial.travel:.2f}m",
                        file=sys.stderr, flush=True,
                    )
                if result['kind']=='hold':
                    if not self.manual.navigation_command(self.state['session_id'],self.owner,result['seq'],0.,0.,None):
                        raise RuntimeError('运控会话已无法接收零速等待')
                    self.state.update(command={'vx':0., 'wz':0.})
                if self.trial.holding:
                    message='零速等重规划：保留当前路线，等待新的有效速度建议。'
                elif motion['phase']=='walking':
                    message='正在跟踪当前路线，持续核验位姿与局部障碍。'
                elif self.state['command'] is not None:
                    message='已提交执行首帧速度，等待运控板确认行走模式。'
                elif control_ready:
                    message='运控就绪，等待执行首帧：正在按当前站立位姿生成新鲜局部速度。'
                else:
                    message='正在自检：等待运控完成站立和控制权检查。'
                self.state.update(phase=motion['phase'],message=message,travel_m=self.trial.travel)
            except (ValueError,RuntimeError) as exc:self._stop(str(exc))

    def feed_failed(self,reason):
        with self.lock:
            self.feed_error=str(reason);self.valid_until=-math.inf
            self._stop('导航数据失效：'+self.feed_error)

    def start_polling(self):
        if self.thread is not None:return
        def loop():
            feed=self.feed_factory()
            try:
                while not self.closed.is_set():
                    try:self.update(*feed.read())
                    except ProposalUnavailable as exc:
                        # A complete nonce-matched reply leaves the pipe aligned.
                        # Revoke permission immediately, but keep polling instead
                        # of paying SSH/Python startup plus a 300 ms reconnect gap.
                        self.feed_failed(exc)
                    except (OSError,ValueError,KeyError,RuntimeError,TimeoutError,TypeError) as exc:
                        self.feed_failed(exc)
                        feed.close();self.closed.wait(.3)
                    self.closed.wait(.025)
            finally:feed.close()
        self.thread=threading.Thread(target=loop,daemon=True,name='navigation-execution-feed');self.thread.start()

    def close(self):
        self.closed.set()
        with self.lock:self._stop('导航执行器关闭，已撤销执行')
        if self.thread:self.thread.join(timeout=2)
