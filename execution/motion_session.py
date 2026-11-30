"""Streamed SSH supervisor; never changes or imports the user's walking script."""
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import time
import uuid

SCRIPT = Path('/home/ubuntu/walker_nav/manual_walk.py')
SCRIPT_HASH = '551a5084ea7229719de3a64e8096f1378675bb0e92d12339a02b433c66c81669'
LIBRARIES = {
    'libRLControlPlugin.so': '94f65114d936e14ddb36bb8eb2664f63cac0afa01bcbff179475b71fbdf94253',
    'libx_humanoid_rl_sdk.so': '80dcaa4e9994f8d085d3b8a2e82051dc6baea4a8e00c3f5582f4a2b3e3ec67b1',
}
LOCK = '/tmp/walker-manual-web-%s.lock' % os.getuid()
CONFIRMED = '已收到站立服务成功响应和新的站立反馈'


def inspect_installation():
    """Read files/process metadata only. No ROS node or mode service."""
    if hashlib.sha256(SCRIPT.read_bytes()).hexdigest() != SCRIPT_HASH:
        raise RuntimeError('manual_walk.py 已变化，请重新核对后更新网页接入。')
    for name, expected in LIBRARIES.items():
        path = Path('/home/ubuntu/ros2ws/install/rl_control/lib') / name
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise RuntimeError('运控库版本与核查记录不一致。')
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            args = path.read_bytes().split(b'\0')
            if (str(SCRIPT).encode() in args and b'--execute' in args) or b'walker-web-motion-worker' in args:
                return {'ready': False, 'message': '运控板已有手动行走脚本运行，不能重复启动。'}
        except (OSError, PermissionError):
            continue
    return {'ready': True, 'message': '运控板已连接，脚本与运控版本已核对；启动后由脚本检查站立及控制权。'}


def supervise(command, lock_path=LOCK, lease_seconds=2.0, control_input=False):
    """One child; explicit fresh handshake; expired leases use its SIGINT cleanup."""
    lock_fd = os.open(lock_path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        os.close(lock_fd)
        print(json.dumps({'event': 'rejected', 'message': '已有网页手动行走会话，未重复启动。'}), flush=True)
        return 1
    selector = selectors.DefaultSelector()
    selector.register(sys.stdin.fileno(), selectors.EVENT_READ, 'input')
    buffers = {'input': b'', 'child': b''}
    child = None
    stop_requested = False
    stop_sent = False
    stop_confirmed = False
    last_heartbeat = time.monotonic()
    nonce = uuid.uuid4().hex
    output_fd = sys.stdout.fileno()
    os.set_blocking(output_fd, False)
    output_failed = False

    def forward(message):
        nonlocal stop_requested
        if not control_input:
            return
        try:
            packet = (json.dumps(message) + '\n').encode()
            if os.write(child.stdin.fileno(), packet) != len(packet):
                raise OSError('partial control write')
        except (OSError, ValueError):
            stop_requested = True

    def emit(event, **fields):
        nonlocal stop_requested, output_failed
        if output_failed:
            return
        try:
            # Logs must never block the same loop that enforces the lease.
            packet = (json.dumps({'event': event, **fields}, ensure_ascii=False) + '\n').encode()
            if os.write(output_fd, packet) != len(packet):
                raise OSError('partial status write')
        except (OSError, ValueError):
            output_failed = True
            stop_requested = True

    def request_stop(*unused):
        nonlocal stop_requested
        stop_requested = True

    previous = {s: signal.signal(s, request_stop) for s in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM)}
    try:
        emit('ready', nonce=nonce, monotonic=time.monotonic())
        while True:
            if time.monotonic() - last_heartbeat > lease_seconds:
                stop_requested = True
            if stop_requested and child is None:
                emit('exit', returncode=0, stop_confirmed=False, launched=False)
                return 0
            if stop_requested and not stop_sent:
                stop_sent = True
                try:
                    child.send_signal(signal.SIGINT)
                except ProcessLookupError:
                    pass
                emit('stopping', message='已请求脚本退出：零速度 → 站立。')
            events = selector.select(.05)
            for key, _ in events:
                kind = key.data
                chunk = os.read(key.fd, 4096)
                if not chunk:
                    selector.unregister(key.fd)
                    if kind == 'input':
                        stop_requested = True
                    continue
                buffers[kind] += chunk
                if len(buffers[kind]) > 65536:
                    stop_requested = True
                    buffers[kind] = b''
                while b'\n' in buffers[kind]:
                    line, buffers[kind] = buffers[kind].split(b'\n', 1)
                    if kind == 'child':
                        text = line.decode(errors='replace')[-700:]
                        if text == 'WALKER_NAV_STANDING_READY_V1':
                            emit('control_ready');continue
                        if text == 'WALKER_NAV_WALKING_V1':
                            emit('walking');continue
                        stop_confirmed |= CONFIRMED in text
                        emit('log', message=text)
                        if text.startswith(('正在发送前进速度', '正在发送 vx=')):
                            emit('walking')
                        continue
                    try:
                        message = json.loads(line)
                        if not isinstance(message, dict):
                            raise ValueError('invalid input')
                        action = message.get('action')
                        if action == 'stop':
                            stop_requested = True
                        elif action == 'start' and message.get('nonce') == nonce and child is None and not stop_requested:
                            last_heartbeat = time.monotonic()
                            child = subprocess.Popen(command, stdin=subprocess.PIPE if control_input else subprocess.DEVNULL, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, start_new_session=True, pass_fds=(lock_fd,))
                            if control_input:
                                os.set_blocking(child.stdin.fileno(), False)
                            selector.register(child.stdout.fileno(), selectors.EVENT_READ, 'child')
                            emit('starting')
                        elif action == 'heartbeat' and child is not None and not stop_requested:
                            last_heartbeat = time.monotonic()
                            forward(message)
                        elif action in ('command', 'hold') and child is not None and not stop_requested:
                            # The worker validates axes and ordering before any publication.
                            # A command does not renew this supervisor's heartbeat lease.
                            forward(message)
                        else:
                            stop_requested = True
                    except (ValueError, TypeError):
                        stop_requested = True
            # Drain pipe before returning, including the script's stop confirmation.
            if child is not None and child.poll() is not None and not any(k.data == 'child' for k in selector.get_map().values()):
                emit('exit', returncode=child.returncode, stop_confirmed=stop_confirmed, launched=True)
                return child.returncode
    finally:
        if child is not None:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                # Keep the lock and the SSH channel while its original cleanup runs.
                child.wait()
            child.stdout.close()
            if child.stdin is not None:
                child.stdin.close()
        selector.close()
        os.close(lock_fd)
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def main():
    try:
        check = inspect_installation()
        if sys.argv[1:] == ['check']:
            print(json.dumps(check, ensure_ascii=False), flush=True)
            return 0
        if len(sys.argv) not in (3, 4) or sys.argv[1] not in ('run','navigation'):
            raise ValueError('invalid operation')
        speed = float(sys.argv[2])
        if not math.isfinite(speed) or not 0 < abs(speed) <= .50:
            raise ValueError('invalid speed')
        walk_mode = sys.argv[3] if len(sys.argv) == 4 else 'full'
        if walk_mode not in ('full', 'half'):
            raise ValueError('invalid walk mode')
        if not check['ready']:
            raise RuntimeError(check['message'])
        # WORKER_SOURCE is injected by the Mac; no files are installed or changed.
        worker = globals().get('WORKER_SOURCE')
        if not worker:
            raise RuntimeError('dynamic adapter source missing')
        return supervise(['python3', '-u', '-B', '-c', worker, str(speed),
                          *(['--navigation'] if sys.argv[1]=='navigation' else []),
                          '--walk-mode=' + walk_mode,
                          'walker-web-motion-worker'], control_input=True)
    except Exception as exc:
        print(json.dumps({'event': 'rejected', 'ready': False, 'message': str(exc)}, ensure_ascii=False), flush=True)
        return 1


if __name__ == '__main__':
    sys.exit(main())
