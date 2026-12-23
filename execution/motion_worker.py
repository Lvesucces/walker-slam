"""Streamed adapter for the pinned user script. No ROS imports until main()."""
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time
import types

SCRIPT = Path('/home/ubuntu/walker_nav/manual_walk.py')
SCRIPT_HASH = '551a5084ea7229719de3a64e8096f1378675bb0e92d12339a02b433c66c81669'
WALK_MODES = ('full', 'half')
DEFAULT_WALK_MODE = 'full'
YAW_LEASE = .65
CONTROL_TTL = 1.0
SESSION_LEASE = 2.0
STANDING_CHECK_TIMEOUT = 5.0
CONTROL_READY = 'WALKER_NAV_STANDING_READY_V1'
# Before switching WALK -> STAND, hold zero velocity in WALK mode long enough
# for the RL controller's internal ~0.60 m/s^2 decel ramp plus one half-step
# settle (~0.45 s at 1.22 Hz), preventing mid-stride stumble on sudden STAND.
STAND_DECEL_RATE = .60
STAND_SETTLE_MARGIN = .45
STAND_SETTLE_MAX = .90


def validate_command(frame):
    if set(frame) != {'action', 'seq', 'vx', 'wz'} or frame['action'] != 'command':
        raise ValueError('invalid command fields')
    if type(frame['seq']) is not int or not 0 < frame['seq'] <= 9007199254740991:
        raise ValueError('invalid sequence')
    for name, limit in (('vx', .50), ('wz', .50)):
        value = frame[name]
        if type(value) not in (int, float) or not math.isfinite(value) or abs(value) > limit:
            raise ValueError('invalid ' + name)
    if frame['vx'] == 0:
        raise ValueError('use stop to end translation')


class VelocityState:
    def __init__(self, vx, now=time.monotonic, walk_mode=None, yaw_tracker=None):
        validate_command(dict(action='command', seq=1, vx=vx, wz=0))
        self.now = now
        self.walk_mode = normalize_walk_mode(walk_mode)
        self.yaw_tracker = YawRateTracker(output_limit=.50) if yaw_tracker is None else yaw_tracker
        self.frame = dict(action='command', seq=0, vx=vx, wz=0.)
        self.last_seen = self.last_yaw = self.last_velocity = now()
        self.actual_vx = 0.
        self.revoked = -1
        self.closed = False
        self.last_nonzero_at = None
        self.last_nonzero_vx = 0.

    def _expire_yaw(self):
        if self.now() - self.last_yaw >= YAW_LEASE:
            self.revoked = max(self.revoked, self.frame['seq'])

    def accept(self, frame):
        self._expire_yaw()
        if self.expired():
            return False
        if frame == {'action': 'heartbeat'}:
            self.last_seen = self.now()
            return True
        validate_command(frame)
        if frame['seq'] < self.frame['seq']:
            return False
        if frame['seq'] == self.frame['seq'] and frame != self.frame:
            raise ValueError('conflicting sequence')
        self.frame = dict(frame)
        self.last_seen = self.now()
        if frame['seq'] > self.revoked:
            self.last_yaw = self.now()
        return True

    def expired(self, now=None):
        now = self.now() if now is None else now
        self.closed |= now - self.last_seen >= SESSION_LEASE
        return self.closed

    def reset_velocity(self, now=None):
        self.actual_vx = 0.
        self.last_velocity = self.now() if now is None else now
        self.yaw_tracker.reset()

    def stand_settle_remaining(self, now=None):
        if self.last_nonzero_at is None or self.last_nonzero_vx <= 1e-6:
            return 0.
        now = self.now() if now is None else now
        needed = min(STAND_SETTLE_MAX, self.last_nonzero_vx / STAND_DECEL_RATE + STAND_SETTLE_MARGIN)
        return max(0., needed - max(0., now - self.last_nonzero_at))

    def velocity(self):
        self._expire_yaw()
        now = self.now()
        if self.expired(now):
            self.reset_velocity(now)
            return (0., 0., 0.)
        dt = max(0., min(.1, now - self.last_velocity))
        self.last_velocity = now
        step = .25 * dt
        delta = self.frame['vx'] - self.actual_vx
        self.actual_vx += max(-step, min(step, delta))
        desired_wz = self.frame['wz'] if self.frame['seq'] > self.revoked else 0.
        cmd_wz = self.yaw_tracker.update(desired_wz, dt, now)
        if abs(self.actual_vx) > 1e-6 or abs(cmd_wz) > 1e-6:
            self.last_nonzero_at = now
            self.last_nonzero_vx = max(abs(float(self.actual_vx)), 0.)
        return (float(self.actual_vx), 0., float(cmd_wz))


MAX_NAV_CMD_WZ = .45
# Per-mode navigation forward velocity mapping: (vx_offset, max_cmd_vx).
# Both full (mode=8) and half (mode=5) pass physical vx through 1:1.
# Note: firmware's internal +0.12 in half-body StateMLP::Run compensates the half-body
# policy's own backward zero drift; subtracting 0.12 externally drops cmd_vx into the
# marching-in-place deadzone (verified 2026-11-29).
VX_COMPENSATION = {
    'full': (0., .50),
    'half': (0., .50),
}
# Retired open-loop asymmetric yaw deadzone table; replaced by the 20 Hz waist-IMU
# closed-loop yaw-rate tracker below (modeled on vendor hric_path_tracker).
YAW_LOOP_FREQ_HZ = 20.0
YAW_NOTCH_FREQ_HZ = 1.22
YAW_NOTCH_BW_HZ = 1.22
YAW_LPF_ALPHA = .50
YAW_REF_LAG_TAU = .25
YAW_KP = .40
YAW_KI = .70
YAW_INTEGRAL_LIMIT = .22
YAW_OUTPUT_SLEW = 1.50
YAW_IMU_MAX_AGE = .25
YAW_MAX_STATIONARY_BIAS = .03
YAW_IMU_MIN_CAL_SAMPLES = 10


def normalize_walk_mode(value=DEFAULT_WALK_MODE):
    if value is None:
        return DEFAULT_WALK_MODE
    if value not in WALK_MODES:
        raise ValueError('行走模式只能是 full（全身）或 half（半身）')
    return value


def compensate_nav_vx(vx, walk_mode=DEFAULT_WALK_MODE):
    """Map physical forward speed (m/s) to firmware cmd_vx for the active walk mode."""
    mode = normalize_walk_mode(walk_mode)
    if vx <= 1e-6:
        return 0.
    offset, max_cmd = VX_COMPENSATION[mode]
    return max(0., min(max_cmd, vx - offset))


def compensate_nav_wz(wz, walk_mode=DEFAULT_WALK_MODE):
    """1:1 bounded yaw-rate pass-through (fallback when closed-loop IMU feedback is absent)."""
    normalize_walk_mode(walk_mode)
    if abs(wz) < 1e-6:
        return 0.
    return max(-MAX_NAV_CMD_WZ, min(MAX_NAV_CMD_WZ, float(wz)))


class NotchFilter:
    """DC-normalized 2nd-order notch filter (matches vendor hric_path_tracker)."""
    def __init__(self, fs=YAW_LOOP_FREQ_HZ, f0=YAW_NOTCH_FREQ_HZ, bw=YAW_NOTCH_BW_HZ):
        w0 = 2.0 * math.pi * f0 / fs
        r = 1.0 - 2.0 * math.pi * bw / fs
        if not (0. < r < 1.):
            raise ValueError('invalid notch filter bandwidth')
        b = [1.0, -2.0 * math.cos(w0), 1.0]
        a = [1.0, -2.0 * r * math.cos(w0), r * r]
        gain = sum(a) / sum(b)
        self.b = [v * gain for v in b]
        self.a = a
        self.reset()

    def reset(self):
        self.x = [0.0, 0.0]
        self.y = [0.0, 0.0]

    def filter(self, value):
        y = (self.b[0] * value + self.b[1] * self.x[0] + self.b[2] * self.x[1]
             - self.a[1] * self.y[0] - self.a[2] * self.y[1])
        self.x[1], self.x[0] = self.x[0], value
        self.y[1], self.y[0] = self.y[0], y
        return y


class YawRateTracker:
    """20 Hz waist-IMU yaw-rate PI adapter (modeled on vendor hric_path_tracker).

    Suppresses bipedal 1.22 Hz stepping oscillation with a notch + first-order LPF,
    matches step dynamics via a reference lag model to prevent transient windup,
    and automatically cancels per-robot deadzone/drift without hardcoded offsets.
    Falls back cleanly to 1:1 bounded pass-through whenever IMU feedback is absent
    or stale.
    """
    def __init__(self, *, kp=YAW_KP, ki=YAW_KI, tau_ref=YAW_REF_LAG_TAU,
                 lpf_alpha=YAW_LPF_ALPHA, integral_limit=YAW_INTEGRAL_LIMIT,
                 output_limit=MAX_NAV_CMD_WZ, output_slew=YAW_OUTPUT_SLEW,
                 imu_max_age=YAW_IMU_MAX_AGE):
        self.kp = float(kp)
        self.ki = float(ki)
        self.tau_ref = float(tau_ref)
        self.lpf_alpha = float(lpf_alpha)
        self.integral_limit = float(integral_limit)
        self.output_limit = float(output_limit)
        self.output_slew = float(output_slew)
        self.imu_max_age = float(imu_max_age)
        self.notch = NotchFilter()
        self.bias = 0.0
        self.calibrating = True
        self._cal_sum = 0.0
        self._cal_count = 0
        self._bin_sum = 0.0
        self._bin_count = 0
        self._last_gz = None
        self._last_imu_at = None
        self.reset()

    def observe_imu(self, gz, now):
        if type(gz) not in (int, float) or not math.isfinite(gz) or abs(gz) > 10.0:
            return
        value = float(gz)
        self._last_gz = value
        self._last_imu_at = now
        self._bin_sum += value
        self._bin_count += 1
        if self.calibrating:
            self._cal_sum += value
            self._cal_count += 1

    def finish_calibration(self):
        self.calibrating = False
        count = self._cal_count
        if count >= YAW_IMU_MIN_CAL_SAMPLES:
            mean = self._cal_sum / count
            self.bias = max(-YAW_MAX_STATIONARY_BIAS, min(YAW_MAX_STATIONARY_BIAS, mean))
            return True, self.bias, count
        self.bias = 0.0
        return self._last_imu_at is not None, self.bias, count

    def reset(self):
        self.notch.reset()
        self.lpf_init = False
        self.gz_filt = 0.0
        self.ref_est = 0.0
        self.integral = 0.0
        self.last_output = 0.0
        self._bin_sum = 0.0
        self._bin_count = 0

    def has_fresh_imu(self, now):
        return self._last_imu_at is not None and 0.0 <= now - self._last_imu_at <= self.imu_max_age

    def update(self, desired_wz, dt, now):
        ref = float(desired_wz)
        if not self.has_fresh_imu(now):
            self.reset()
            return max(-self.output_limit, min(self.output_limit, ref))
        if self._bin_count > 0:
            raw_gz = self._bin_sum / self._bin_count
            self._bin_sum = 0.0
            self._bin_count = 0
        else:
            raw_gz = self._last_gz
        gz = raw_gz - self.bias
        gz_notch = self.notch.filter(gz)
        if not self.lpf_init:
            self.gz_filt = gz_notch
            self.lpf_init = True
        else:
            self.gz_filt = (1.0 - self.lpf_alpha) * self.gz_filt + self.lpf_alpha * gz_notch
        if dt > 0.0 and self.tau_ref > 0.0:
            a_ref = dt / (self.tau_ref + dt)
            self.ref_est += a_ref * (ref - self.ref_est)
        else:
            self.ref_est = ref
        err = self.ref_est - self.gz_filt
        raw_cmd = ref + self.kp * err + self.integral
        sat_hi = raw_cmd > self.output_limit and err > 0.0
        sat_lo = raw_cmd < -self.output_limit and err < 0.0
        if dt > 0.0 and not (sat_hi or sat_lo):
            self.integral = max(-self.integral_limit,
                                min(self.integral_limit, self.integral + self.ki * err * dt))
        target = max(-self.output_limit, min(self.output_limit, ref + self.kp * err + self.integral))
        if dt > 0.0 and self.output_slew > 0.0:
            step = self.output_slew * dt
            target = self.last_output + max(-step, min(step, target - self.last_output))
        self.last_output = float(max(-self.output_limit, min(self.output_limit, target)))
        return self.last_output


def attach_imu_feedback(raw, control):
    """Attach a read-only RELIABLE /imu subscriber on raw.node (matches motion board /imu QoS)."""
    node = getattr(raw, 'node', None)
    tracker = getattr(control, 'yaw_tracker', None)
    if node is None or tracker is None:
        return False
    try:
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from sensor_msgs.msg import Imu
        old_sub = getattr(raw, '_walker_imu_sub', None)
        if old_sub is not None and hasattr(node, 'destroy_subscription'):
            try:
                node.destroy_subscription(old_sub)
            except Exception:
                pass
        qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        raw._walker_imu_sub = node.create_subscription(
            Imu, '/imu',
            lambda msg: tracker.observe_imu(msg.angular_velocity.z, raw.now()),
            qos,
        )
        return True
    except Exception:
        return False


def wait_for_imu_samples(script, io, control, stopping, timeout=0.8):
    """If FastDDS /imu discovery lagged during standing check, wait briefly and retry once."""
    tracker = getattr(control, 'yaw_tracker', None)
    raw = getattr(io, 'raw', io)
    if tracker is None or getattr(raw, 'node', None) is None:
        return
    if tracker._cal_count >= YAW_IMU_MIN_CAL_SAMPLES:
        return
    started = io.now()
    retried = False
    while io.now() - started < timeout and tracker._cal_count < YAW_IMU_MIN_CAL_SAMPLES:
        if stopping():
            raise script.StopRequested()
        if not script.healthy(io.observe(), io.now(), {3}):
            break
        if not retried and tracker._cal_count == 0 and io.now() - started >= 0.35:
            attach_imu_feedback(raw, control)
            retried = True
        script.tick(io)


def parse_worker_flags(argv):
    navigation = False
    walk_mode = DEFAULT_WALK_MODE
    for arg in argv:
        if arg == '--navigation':
            navigation = True
        elif arg.startswith('--walk-mode='):
            walk_mode = normalize_walk_mode(arg.split('=', 1)[1])
    return navigation, walk_mode


class NavigationVelocityState(VelocityState):
    """Each speed has a deadline. Only loss of the session lease closes the receiver."""
    def __init__(self,now=time.monotonic,walk_mode=DEFAULT_WALK_MODE,yaw_tracker=None):
        super().__init__(.05,now,walk_mode=walk_mode,yaw_tracker=YawRateTracker() if yaw_tracker is None else yaw_tracker)
        self.frame.update(vx=0.)
        self.actual_wz=0.
        self.deadline=None
        self.ready_for_command = False

    def accept(self,frame):
        now = self.now()
        if self.expired(now):return False
        if frame=={'action':'heartbeat'}:
            self.last_seen=now;return True
        if not self.ready_for_command:
            return False
        if not isinstance(frame, dict):raise ValueError('invalid navigation frame')
        hold = frame.get('action') == 'hold'
        if hold:
            if set(frame) != {'action', 'seq'}:raise ValueError('invalid navigation hold')
        elif set(frame)!={'action','seq','vx','wz','deadline'} or frame.get('action')!='command':
            raise ValueError('invalid navigation command')
        if type(frame['seq']) is not int or not 0<frame['seq']<=9007199254740991:raise ValueError('invalid sequence')
        if frame['seq']<self.frame['seq']:return False
        if frame['seq']==self.frame['seq']:
            if frame!=self.frame:raise ValueError('conflicting sequence')
            return False
        if not hold:
            if any(type(frame[k]) not in (int,float) or not math.isfinite(frame[k]) for k in ('vx','wz','deadline')):raise ValueError('invalid navigation number')
            if frame['vx']<0:raise ValueError('navigation velocity outside bounds')
            if frame['deadline']>now+CONTROL_TTL:raise ValueError('overlong navigation deadline')
        if hold or not self.has_fresh_command(now):
            self.reset_velocity(now)
        self.frame = dict(frame)
        self.deadline = None if hold else frame['deadline']
        if not hold and not self.has_fresh_command(now):
            self.reset_velocity(now)
            return False  # A newer frame can expire in transit. It still retires earlier sequences.
        self.last_seen=now
        return True

    def has_fresh_command(self, now=None):
        now = self.now() if now is None else now
        return self.deadline is not None and now < self.deadline

    def reset_velocity(self, now=None):
        super().reset_velocity(now)
        self.actual_wz = 0.
        self.yaw_tracker.reset()

    def velocity(self):
        now=self.now()
        if self.expired(now) or not self.has_fresh_command(now):
            self.reset_velocity(now)
            return (0.,0.,0.)
        dt=max(0.,min(.1,now-self.last_velocity));self.last_velocity=now
        step=.25*dt
        target=self.frame['vx']
        target_wz=float(self.frame['wz'])
        # Ramp increases only; a slower/zero new control is never overshot.
        self.actual_vx=min(target,self.actual_vx+step)
        if self.actual_vx<=1e-6 and abs(target_wz)<=1e-6:
            self.actual_wz=0.
            self.yaw_tracker.reset()
            return (0.,0.,0.)
        if self.actual_vx<=1e-6:
            desired_wz=target_wz
        else:
            desired_wz=(target_wz*self.actual_vx/target) if target else 0.
        w_step=.80*dt
        delta_w=desired_wz-self.actual_wz
        self.actual_wz+=max(-w_step,min(w_step,delta_w))
        cmd_vx=compensate_nav_vx(self.actual_vx, self.walk_mode) if self.actual_vx>1e-6 else 0.
        cmd_wz=self.yaw_tracker.update(self.actual_wz, dt, now)
        self.last_nonzero_at = now
        self.last_nonzero_vx = max(abs(float(cmd_vx)), 0.)
        return float(cmd_vx),0.,float(cmd_wz)


class DynamicTransport:
    def __init__(self, raw, control, pump):
        self.raw, self.control, self.pump = raw, control, pump

    def __getattr__(self, name):
        return getattr(self.raw, name)

    def spin(self, seconds):
        self.pump()
        self.raw.spin(seconds)
        self.pump()

    def publish(self, vx, vy=0., wz=0.):
        # All startup and cleanup zeros belong to the original state machine.
        if (vx, vy, wz) == (0., 0., 0.):
            self.control.reset_velocity()
            return self.raw.publish(0., 0., 0.)
        return self.publish_control()

    def publish_control(self):
        self.pump()
        return self.raw.publish(*self.control.velocity())


class InputPump:
    def __init__(self, control, fd):
        self.control, self.fd, self.buffer = control, fd, b''
        os.set_blocking(fd, False)

    def __call__(self):
        if self.control.expired():
            return
        try:
            # Bound work so input floods cannot starve ROS checks or cleanup.
            for _ in range(4):
                try:
                    chunk = os.read(self.fd, 4096)
                except BlockingIOError:
                    break
                if not chunk:
                    self.control.closed = True
                    return
                self.buffer += chunk
                if len(self.buffer) > 16384:
                    raise ValueError('control input overflow')
                while b'\n' in self.buffer:
                    line, self.buffer = self.buffer.split(b'\n', 1)
                    self.control.accept(json.loads(line))
        except (OSError, ValueError, TypeError, KeyError):
            self.control.closed = True


def load_script(path=SCRIPT):
    source = path.read_bytes()
    if hashlib.sha256(source).hexdigest() != SCRIPT_HASH:
        raise RuntimeError('manual_walk.py changed; review required')
    module = types.ModuleType('walker_user_manual')
    module.__file__ = str(path)
    sys.modules[module.__name__] = module
    exec(compile(source, str(path), 'exec'), module.__dict__)
    return module


def run_navigation(script, io, control, stopping, emit):
    def report(message):
        try:
            emit(message)
        except (OSError, ValueError):
            pass

    active = False
    request_started = False
    walk_future = None
    result = 0
    try:
        emit('检查控制器、站立状态、ROS 控制权及其他速度发送者……')
        deadline = io.now() + STANDING_CHECK_TIMEOUT
        quiet_since = None
        while True:
            if stopping():
                raise script.StopRequested()
            observation = io.observe()
            now = io.now()
            if script.healthy(observation, now, {3}):
                if quiet_since is None:
                    quiet_since = now
                if now - quiet_since >= 1.0:
                    break
            else:
                quiet_since = None
            if now >= deadline:
                raise RuntimeError('启动检查未通过：需新鲜站立反馈、ROS 控制位 true、正确端点且无其他速度消息')
            script.tick(io)

        # Drain frames while the worker still accepts only heartbeats.
        if stopping():
            raise script.StopRequested()
        wait_for_imu_samples(script, io, control, stopping)
        imu_ok, imu_bias, imu_samples = control.yaw_tracker.finish_calibration()
        if imu_ok:
            emit(f'已接入腰部 IMU 角速度闭环（零偏 {imu_bias:+.4f} rad/s，{imu_samples} 样本，1.22 Hz 陷波 + PI）。')
        else:
            emit('未收到腰部 IMU 反馈，导航偏航保持 1:1 直通。')
        control.ready_for_command = True
        emit(CONTROL_READY)
        while True:
            if stopping():
                raise script.StopRequested()
            observation = io.observe()
            if not script.healthy(observation, io.now(), {3}):
                raise RuntimeError('等待首条导航速度时，站立反馈或控制权已失效')
            if control.has_fresh_command():
                io.publish(0., 0., 0.)
                sequence_before_walk = io.observe().sequence
                if stopping():
                    raise script.StopRequested()
                if control.has_fresh_command():
                    active = True
                    request_started = True
                    walk_future = io.request_mode(4)
                    break
            io.spin(.02)

        deadline = io.now() + 3.0
        while True:
            if stopping():
                raise script.StopRequested()
            observation = io.observe()
            if not script.healthy(observation, io.now(), {3, 4, 5, 8}):
                raise RuntimeError('切换行走时状态失效、控制权变化或出现其他速度发送者')
            reply = script.mode_reply(walk_future)
            if reply is not None:
                if not reply.success or reply.error_code != 0:
                    raise RuntimeError('控制器拒绝行走模式')
                if observation.mode in {5, 8} and observation.sequence > sequence_before_walk:
                    break
            if io.now() >= deadline:
                raise RuntimeError('等待行走响应或新行走反馈超时')
            io.publish(0., 0., 0.)
            script.tick(io)

        emit('WALKER_NAV_WALKING_V1')
        while not stopping():
            if not script.healthy(io.observe(), io.now(), {5, 8}):
                raise RuntimeError('反馈超时、模式/控制权异常或检测到竞争速度消息，已停止非零速度输出')
            io.publish_control()
            script.tick(io)

        settle = control.stand_settle_remaining(io.now())
        if settle > 0.:
            emit(f'正在减速踏稳（{settle:.2f} s 后切换站立）……')
            settle_deadline = io.now() + settle
            while io.now() < settle_deadline:
                if not script.healthy(io.observe(), io.now(), {5, 8}):
                    break
                io.publish(0., 0., 0.)
                script.tick(io)
    except script.StopRequested:
        if not active:
            report('已取消，尚未发送控制指令。')
    except Exception as exc:
        report('错误：' + str(exc))
        result = 1
    finally:
        try:
            if active and not script.cleanup(io, walk_future, request_started, report):
                result = 2
        finally:
            try:
                io.close()
            except Exception as exc:
                report('关闭连接失败：' + str(exc))
                result = 2
    return result


def run_manual(script, io, control, speed, stopping, emit):
    """Manual direct-control state machine with waist-IMU yaw closed-loop and settle-before-STAND."""
    def report(message):
        try:
            emit(message)
        except (OSError, ValueError):
            pass

    active = False
    request_started = False
    walk_future = None
    result = 0
    try:
        vx, vy, wz = script.validate_velocity(speed, 0.0, 0.0, require_motion=True)
        emit('检查控制器、站立状态、ROS 控制权及其他速度发送者……')
        deadline = io.now() + STANDING_CHECK_TIMEOUT
        quiet_since = None
        while True:
            if stopping():
                raise script.StopRequested()
            observation = io.observe()
            now = io.now()
            if script.healthy(observation, now, {3}):
                if quiet_since is None:
                    quiet_since = now
                if now - quiet_since >= 1.0:
                    break
            else:
                quiet_since = None
            if now >= deadline:
                raise RuntimeError('启动检查未通过：需新鲜站立反馈、ROS 控制位 true、正确端点且无其他速度消息')
            script.tick(io)

        if stopping():
            raise script.StopRequested()
        wait_for_imu_samples(script, io, control, stopping)
        imu_ok, imu_bias, imu_samples = control.yaw_tracker.finish_calibration()
        if imu_ok:
            emit(f'已接入腰部 IMU 角速度闭环（零偏 {imu_bias:+.4f} rad/s，{imu_samples} 样本，1.22 Hz 陷波 + PI）。')
        else:
            emit('未收到腰部 IMU 反馈，手动偏航保持 1:1 直通。')

        active = True
        io.publish(0., 0., 0.)
        sequence_before_walk = io.observe().sequence
        request_started = True
        walk_future = io.request_mode(4)
        deadline = io.now() + 3.0
        while True:
            if stopping():
                raise script.StopRequested()
            observation = io.observe()
            if not script.healthy(observation, io.now(), {3, 4, 5, 8}):
                raise RuntimeError('切换行走时状态失效、控制权变化或出现其他速度发送者')
            reply = script.mode_reply(walk_future)
            if reply is not None:
                if not reply.success or reply.error_code != 0:
                    raise RuntimeError('控制器拒绝行走模式')
                if observation.mode in {5, 8} and observation.sequence > sequence_before_walk:
                    break
            if io.now() >= deadline:
                raise RuntimeError('等待行走响应或新行走反馈超时')
            io.publish(0., 0., 0.)
            script.tick(io)

        emit(f'正在发送 vx={vx:.3f} m/s，vy={vy:.3f} m/s，wz={wz:.3f} rad/s，20 Hz。'
             '按 Ctrl+C 将三个轴归零并请求站立。')
        while not stopping():
            if not script.healthy(io.observe(), io.now(), {5, 8}):
                raise RuntimeError('反馈超时、模式/控制权异常或检测到竞争速度消息，已停止非零速度输出')
            io.publish_control()
            script.tick(io)

        settle = control.stand_settle_remaining(io.now())
        if settle > 0.:
            emit(f'正在减速踏稳（{settle:.2f} s 后切换站立）……')
            settle_deadline = io.now() + settle
            while io.now() < settle_deadline:
                if not script.healthy(io.observe(), io.now(), {5, 8}):
                    break
                io.publish(0., 0., 0.)
                script.tick(io)
    except script.StopRequested:
        if not active:
            report('已取消，尚未发送控制指令。')
    except Exception as exc:
        report('错误：' + str(exc))
        result = 1
    finally:
        try:
            if active and not script.cleanup(io, walk_future, request_started, report):
                result = 2
        finally:
            try:
                io.close()
            except Exception as exc:
                report('关闭连接失败：' + str(exc))
                result = 2
    return result


def run_adapter(script,raw,control,pump,stop,speed,emit):
    io=DynamicTransport(raw,control,pump)
    def stopping():
        pump()
        return stop() or control.expired()
    if isinstance(control,NavigationVelocityState):
        return run_navigation(script,io,control,stopping,emit)
    return run_manual(script,io,control,speed,stopping,emit)


def main():
    navigation, walk_mode = parse_worker_flags(sys.argv[2:])
    script=load_script();script.verify_installation()
    with script.SignalStop() as stop:
        raw=script.RosTransport(swing_arm=(walk_mode == 'full'))
        control=(NavigationVelocityState(walk_mode=walk_mode) if navigation
                 else VelocityState(float(sys.argv[1]), walk_mode=walk_mode))
        attach_imu_feedback(raw, control)
        pump=InputPump(control,sys.stdin.fileno())
        return run_adapter(script,raw,control,pump,stop.is_set,float(sys.argv[1]),lambda message:print(message,flush=True))


if __name__ == '__main__':
    sys.exit(main())
