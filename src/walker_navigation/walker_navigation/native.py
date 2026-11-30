"""Private bounded request pipe to the computational-only Nav2 process."""
import json
import os
from pathlib import Path
import select
import subprocess
import time


class NativeWorker:
    def __init__(self,root):
        self.root=Path(root);self.process=None;self.buffer=b'';self.log=None
    def close(self):
        if self.process:
            if self.process.poll() is None:
                self.process.terminate()
                try:self.process.wait(timeout=.5)
                except subprocess.TimeoutExpired:self.process.kill();self.process.wait(timeout=.5)
            for stream in (self.process.stdin,self.process.stdout):stream.close()
        if self.log:self.log.close()
        self.process=None;self.log=None;self.buffer=b''
    def compute(self,job,timeout=2.):
        if self.process is None or self.process.poll() is not None:
            self.close();self.log=open(self.root/'logs/navigation-compute.log','ab',buffering=0)
            env=dict(os.environ,ROS_DOMAIN_ID='91',ROS_LOCALHOST_ONLY='1',RCL_LOGGING_USE_STDOUT='0');env.pop('FASTRTPS_DEFAULT_PROFILES_FILE',None)
            self.process=subprocess.Popen([str(self.root/'install/walker_navigation/lib/walker_navigation/nav2_preview'),'--ros-args','--log-level','error'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,env=env)
        payload=json.dumps(job,separators=(',',':'),allow_nan=False).encode()+b'\n'
        if len(payload)>2*1024*1024:raise ValueError('Native snapshot exceeds limit')
        deadline=time.monotonic()+timeout
        try:
            self.process.stdin.write(payload);self.process.stdin.flush()
            while time.monotonic()<deadline:
                while b'\n' in self.buffer:
                    line,self.buffer=self.buffer.split(b'\n',1)
                    if line.startswith(b'WALKER_NAV2_JSON='):
                        result=json.loads(line.split(b'=',1)[1])
                        if result.get('id')!=job['id'] or result.get('execution_available') is not False:raise ValueError('Mismatched native response')
                        return result
                if not select.select([self.process.stdout],[],[],max(0,deadline-time.monotonic()))[0]:break
                chunk=os.read(self.process.stdout.fileno(),65536)
                if not chunk:raise RuntimeError('Nav2 computation process exited')
                self.buffer+=chunk
                if len(self.buffer)>2*1024*1024:raise ValueError('Native response exceeds limit')
            raise TimeoutError('Nav2 calculation exceeded its time budget')
        except Exception:self.close();raise
