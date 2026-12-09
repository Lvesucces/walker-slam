"""Session and time checks shared by the native Nav2 bridge and execution daemon."""
from collections import deque
import json
import math
import time
from pathlib import Path

from .state import INPUT_MAX_AGE, LOCAL_COMPUTE_BUDGET


class ExecutionLease:
    fields = ('nav_session_id', 'command_id', 'goal_id')

    def __init__(self, runtime):
        self.path = Path(runtime) / 'navigation-native-execution.json'
        self.next_write = 0.
        self.owner = None

    def renew(self, trial, binding, now):
        if trial == self.owner and now < self.next_write:
            return
        data = {key: binding[key] for key in self.fields}
        data.update(trial=trial, issued=now, expires=now + 1.)
        temporary = self.path.with_suffix('.tmp')
        temporary.write_text(json.dumps(data, allow_nan=False))
        temporary.replace(self.path)
        self.owner = trial
        self.next_write = now + .2

    def current(self, session, now):
        try:
            record = json.loads(self.path.read_text())
            if (0 <= now - record['issued'] < 1. and now < record['expires']
                    and all(record[key] == session[key] for key in self.fields)
                    and isinstance(record['trial'], str) and record['trial']):
                return record['trial']
        except (OSError, TypeError, ValueError, KeyError):
            pass
        return None

    def clear(self):
        self.path.unlink(missing_ok=True)
        self.owner = None


def finite_number(value):
    return type(value) in (float, int) and math.isfinite(value)


class CycleGate:
    """Accept only private controller cycles computed for this instance and a bound path."""
    def __init__(self, instance, motion):
        self.instance = instance
        self.motion = motion
        self.paths = deque(maxlen=16)
        self.sequence = -1
        self.reset(0)

    def reset(self, stamp_ns):
        self.start_ns = stamp_ns
        self.paths.clear()

    def record_path(self, stamp_ns):
        if stamp_ns >= self.start_ns and stamp_ns not in self.paths:
            self.paths.append(stamp_ns)

    def accept(self, msg, now):
        if not isinstance(msg, dict) or msg.get('instance_id') != self.instance or msg.get('frame_id') != 'walker_map':
            return False
        keys = ('sequence', 'stamp_ns', 'input_stamp_ns', 'path_stamp_ns')
        if any(type(msg.get(k)) is not int for k in keys):
            return False
        stamp = msg['stamp_ns'] / 1e9
        if (msg['sequence'] <= self.sequence or msg['stamp_ns'] < self.start_ns
                or not 0 <= now - stamp <= LOCAL_COMPUTE_BUDGET
                or not 0 <= now - msg['input_stamp_ns'] / 1e9 < INPUT_MAX_AGE
                or msg['input_stamp_ns'] > msg['stamp_ns']
                or msg['path_stamp_ns'] not in self.paths):
            return False
        self.sequence = msg['sequence']
        control = msg.get('control')
        trajectory = msg.get('trajectory')
        if not isinstance(control, list) or len(control) != 2 or not all(map(finite_number, control)):
            return False
        v, w = control
        allow_in_place = self.motion.get('model') == 'diff_drive'
        if (not 0 <= v <= self.motion['max_speed'] + 1e-5
                or abs(w) > self.motion['max_yaw_rate'] + 1e-5
                or (not allow_in_place and abs(w) * self.motion['min_turning_radius'] > v + 1e-5)):
            return False
        if msg.get('state') != 'tracking' or not isinstance(trajectory, list) or not 2 <= len(trajectory) <= 1024:
            return False
        if not all(isinstance(p, list) and len(p) == 3 and all(map(finite_number, p)) for p in trajectory):
            return False
        return True


class ActionTimeout(RuntimeError):
    pass


class ActionSlot:
    """Serialize replacement goals, including cancellation before the send is acknowledged."""
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.deadline = None
        self.key = None
        self.sent = self.handle = self.result = self.cancel = None
        self.revoked = False

    def start(self, key, client, goal):
        if self.key is not None:
            raise RuntimeError('Previous Nav2 goal is still in flight')
        self.deadline = self.clock() + 3.
        self.sent = client.send_goal_async(goal)
        self.key = key
        self.revoked = False

    def revoke(self):
        if self.key is not None and not self.revoked:
            self.deadline = self.clock() + 3.
            self.revoked = True

    def poll(self):
        if self.key is None:
            return None
        if self.handle is None:
            if not self.sent.done():
                if self.clock() >= self.deadline:
                    raise ActionTimeout('Nav2 未确认任务请求')
                return None
            self.handle = self.sent.result()
            if self.handle is None or not self.handle.accepted:
                return self.finish(None)
            self.result = self.handle.get_result_async()
            if not self.revoked:
                self.deadline = self.clock() + 6. if self.key[1] == 'plan' else None
        if self.revoked and self.cancel is None:
            self.cancel = self.handle.cancel_goal_async()
        if self.result.done():
            return self.finish(self.result.result())
        if self.deadline is not None and self.clock() >= self.deadline:
            raise ActionTimeout('Nav2 取消或规划结果超时')
        return None

    def finish(self, result):
        event = self.key, self.revoked, result
        self.__init__(self.clock)
        return event
