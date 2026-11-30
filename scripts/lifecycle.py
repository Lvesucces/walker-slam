#!/usr/bin/env python3
"""Manage only processes carrying our random token, PID and Linux start time."""
import json
import os
import pathlib
import signal
import subprocess
import time
import uuid

ROOT = pathlib.Path('/mnt/walker-slam')

def start_time(pid):
    return pathlib.Path(f'/proc/{pid}/stat').read_text().split(') ', 1)[1].split()[19]

class Manager:
    def __init__(self, directory=ROOT / '.runtime', log_directory=ROOT / 'logs'):
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=True)
        self.children = {}
        self.log_directory=log_directory
        log_directory.mkdir(parents=True,exist_ok=True)

    def write_record(self, name, record):
        path = self.directory / (name + '.json')
        temp = path.with_suffix('.tmp')
        temp.write_text(json.dumps(record))
        temp.replace(path)

    def owned(self, name):
        try:
            r = json.loads((self.directory / (name + '.json')).read_text())
            pid = r['pid']
            token = ('WALKER_PROCESS_TOKEN=' + r['token']).encode()
            if start_time(pid) == r['start'] and token in pathlib.Path(f'/proc/{pid}/environ').read_bytes().split(b'\0'):
                return r
        except (OSError, ValueError, KeyError, IndexError):
            pass
        return None

    def running(self, name):
        return self.owned(name) is not None

    def start(self, name, command):
        old = self.owned(name)
        if old:
            return old['pid']
        token = uuid.uuid4().hex
        log = self.log_directory / (name + '.log')
        ready = self.directory / (name + '.ready-' + token + '.json')
        supervisor=['/usr/bin/python3',str(ROOT/'scripts/supervise.py'),name,json.dumps(command),str(log),str(ready)]
        p = subprocess.Popen(supervisor, cwd=ROOT, env={**os.environ, 'WALKER_PROCESS_TOKEN': token},
                             stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        self.children[name] = p
        self.write_record(name, dict(pid=p.pid, start=start_time(p.pid), token=token, command=command))
        # A scheduling delay before the supervisor execs its child must not look
        # like a successful launch. This acknowledges launch, not ROS readiness.
        try:
            deadline=time.monotonic()+5
            while True:
                if p.poll() is not None:raise RuntimeError(f'{name} exited {p.returncode}; see {log}')
                if ready.exists():
                    ack=json.loads(ready.read_text())
                    if ack.get('token')!=token:raise RuntimeError('Unexpected startup acknowledgement')
                    if ack.get('ok') is not True:raise RuntimeError(f'{name} child exited {ack.get("exit_code")}; see {log}')
                    break
                if time.monotonic()>=deadline:raise RuntimeError(f'{name} did not acknowledge startup; see {log}')
                time.sleep(.02)
        except Exception:
            self.stop(name);raise
        finally:ready.unlink(missing_ok=True)
        return p.pid

    def stop(self, name):
        r = self.owned(name)
        if not r:
            return
        # Only the session/group created by start(), never a shared vendor group.
        if os.getpgid(r['pid']) != r['pid']:
            raise RuntimeError('refusing non-project process group')
        os.killpg(r['pid'], signal.SIGINT)
        deadline = time.monotonic() + 8
        while self.owned(name) and time.monotonic() < deadline:
            if name in self.children:
                self.children[name].poll()
            time.sleep(.05)
        if self.owned(name):
            os.killpg(r['pid'], signal.SIGTERM)
            deadline=time.monotonic()+3
            while self.owned(name) and time.monotonic()<deadline:
                if name in self.children:self.children[name].poll()
                time.sleep(.05)
        if self.owned(name):
            os.killpg(r['pid'], signal.SIGKILL)
        if name in self.children:
            self.children[name].wait(timeout=5)
        (self.directory / (name + '.json')).unlink(missing_ok=True)

def start_stack(manager,mapping_command,estimator_command,filter_command=None):
    if manager.running('localization') or ((manager.directory/'localization-session.json').exists() and any(manager.running(n) for n in ('filter','fastlio'))):
        raise RuntimeError('Localization is active; stop localization before mapping')
    if manager.running('navigation'):
        from navigation_runtime import invalidate
        invalidate(manager.directory.parent,manager)
    (manager.directory/'localization-session.json').unlink(missing_ok=True)
    # A restarted input layer must never resume an old estimator/map after a gap.
    if filter_command is not None and not manager.running('filter'):
        manager.stop('fastlio')
        manager.stop('mapping')
    if not manager.running('fastlio'):
        manager.stop('mapping')
    try:
        if filter_command is not None:manager.start('filter',filter_command)
        manager.start('mapping',mapping_command)
        manager.start('fastlio',estimator_command)
    except Exception:
        manager.stop('fastlio')
        manager.stop('mapping')
        if filter_command is not None:manager.stop('filter')
        raise

def main():
    import argparse
    import fcntl
    parser = argparse.ArgumentParser()
    parser.add_argument('action', choices=['start', 'status', 'stop'])
    parser.add_argument('name', nargs='?', default='bridge')
    args = parser.parse_args()
    m = Manager()
    with (m.directory / 'lifecycle.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if args.action == 'start':
            if args.name=='stack':
                start_stack(m,['/bin/bash',str(ROOT/'scripts/run_mapping.sh')],['/bin/bash',str(ROOT/'scripts/run_fastlio.sh')],filter_command=['/bin/bash',str(ROOT/'scripts/run_filter.sh')])
                print('mapping',m.owned('mapping')['pid'],'fastlio',m.owned('fastlio')['pid'])
                return
            if args.name == 'filter' and not m.running('filter') and (m.running('fastlio') or m.running('mapping')):
                raise RuntimeError('filter replacement requires coordinated start stack or reset; refusing to feed retained estimator/map')
            command = ['/bin/bash', str(ROOT / 'scripts' / ('run_' + args.name + '.sh'))]
            print(args.name, m.start(args.name, command))
        elif args.action == 'stop':
            if args.name in ('filter','fastlio','mapping','localization') and m.running('navigation'):
                from navigation_runtime import invalidate
                invalidate(ROOT,m)
            m.stop(args.name)
            print(args.name, 'stopped (owned processes only)')
        else:
            names = sorted({'bridge','filter','fastlio','mapping'} | {p.stem for p in m.directory.glob('*.json') if 'token' in json.loads(p.read_text())}) if args.name == 'all' else [args.name]
            for name in names:
                r = m.owned(name)
                print(name, f"running PID={r['pid']}" if r else 'stopped')

if __name__ == '__main__':
    main()
