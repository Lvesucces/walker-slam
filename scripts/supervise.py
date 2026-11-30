#!/usr/bin/env python3
"""Project process-group member with bounded byte logs (3 x 4MiB)."""
import json
import os
import pathlib
import signal
import subprocess
import sys
import time

def main():
    name=sys.argv[1];command=json.loads(sys.argv[2])
    path=pathlib.Path(sys.argv[3])
    # Parent creates a new session; child inherits it. Signals target this project group.
    child=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL)
    signal.signal(signal.SIGINT,lambda *_:None)
    signal.signal(signal.SIGTERM,lambda *_:None)
    if len(sys.argv)>4:
        # Anchor the immediate-failure check to child creation, not parent spawn.
        time.sleep(.1)
        ready=pathlib.Path(sys.argv[4]);temporary=ready.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(token=os.environ.get('WALKER_PROCESS_TOKEN'),ok=child.poll() is None,exit_code=child.poll())))
        temporary.replace(ready)
    limit=4*1024*1024
    stream=path.open('wb');size=0
    try:
        while True:
            data=os.read(child.stdout.fileno(),65536)
            if not data:break
            if size+len(data)>limit:
                stream.close()
                second=path.with_name(path.name+'.2');first=path.with_name(path.name+'.1')
                second.unlink(missing_ok=True)
                if first.exists():first.replace(second)
                path.replace(first);stream=path.open('wb');size=0
            stream.write(data);stream.flush();size+=len(data)
    finally:stream.close()
    return child.wait()

if __name__=='__main__':sys.exit(main())
