#!/usr/bin/env python3
"""SSH stdio relay to the independent Jetson daemon; never owns its lifetime."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

ROOT=Path('/mnt/walker-slam')
sys.path.insert(0,str(ROOT/'execution'))
from execution_rpc import encode, socket_request


def ensure(root=ROOT):
    runtime=root/'.runtime/execution'; runtime.mkdir(parents=True,exist_ok=True)
    path=runtime/'execution.sock'
    def ready():
        try: return socket_request(path,{'nonce':str(uuid.uuid4()),'action':'snapshot'},timeout=.3).get('ok') is True
        except (OSError,ValueError): return False
    if ready(): return path
    # The daemon has its own flock and durable request journal. It never resumes a task.
    with open(runtime/'daemon.log','ab',buffering=0) as log:
        subprocess.Popen([sys.executable,'-u','-B',str(root/'execution/execution_service.py'),'--root',str(root)],
            stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True,close_fds=True)
    deadline=time.monotonic()+2.
    while time.monotonic()<deadline:
        if ready(): return path
        time.sleep(.05)
    raise RuntimeError('Jetson 执行服务未就绪，请检查项目日志')


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--ensure',action='store_true'); args=parser.parse_args()
    path=ensure() if args.ensure else ROOT/'.runtime/execution/execution.sock'
    while True:
        line=sys.stdin.buffer.readline(4097)
        if not line: return
        if len(line)>4096 or not line.endswith(b'\n'): raise ValueError('请求过大')
        request=json.loads(line)
        # Exactly one dispatch, never retry a mutation after an unknown outcome.
        reply=socket_request(path,request)
        sys.stdout.buffer.write(encode(reply)); sys.stdout.buffer.flush()


if __name__=='__main__': main()
