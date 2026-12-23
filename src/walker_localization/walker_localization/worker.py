"""One cancellable native registration job; no unbounded job/file queue."""
import json
import os
from pathlib import Path
import queue
import shutil
import subprocess
import threading
import time


class Worker:
    def __init__(self,binary,directory,timeout=20):
        self.binary=str(binary);self.directory=Path(directory);self.directory.mkdir(parents=True,exist_ok=True)
        self.timeout=timeout;self.lock=threading.Lock();self.thread=None;self.process=None
        self.cancelled=threading.Event();self.results=queue.Queue(maxsize=1)
    @property
    def busy(self):return self.thread is not None and self.thread.is_alive()
    @property
    def pid(self):
        with self.lock:return self.process.pid if self.process else None
    def start(self,pcd,reference,cache,guess,seed,metadata):
        if self.busy:return False
        self.cancelled.clear();source=self.directory/'source.pcd';deadline=time.monotonic()+self.timeout
        nice=shutil.which('nice')
        command=([nice,'-n','15'] if nice else [])+[self.binary,'--target',str(reference),'--source',str(source),'--seed',str(seed)]
        if cache:command+=['--cache',str(cache)]
        if guess is not None:
            path=self.directory/'guess.txt';path.write_text(' '.join(str(v) for v in guess));command+=['--guess',str(path)]
        def run():
            result=dict(valid=False,reason='worker_failed')
            try:
                if self.cancelled.is_set():raise InterruptedError()
                payload=pcd() if callable(pcd) else pcd
                if self.cancelled.is_set():raise InterruptedError()
                source.write_bytes(payload)
                remaining=deadline-time.monotonic()
                if remaining<=0:raise TimeoutError()
                env=dict(os.environ,OMP_NUM_THREADS='1')
                with self.lock:
                    if self.cancelled.is_set():raise InterruptedError()
                    self.process=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,env=env)
                out,err=self.process.communicate(timeout=remaining)
                if self.process.returncode==0:
                    result=json.loads(out.splitlines()[-1])
                    if not isinstance(result,dict):result=dict(valid=False,reason='invalid_worker_result')
            except subprocess.TimeoutExpired:
                self.process.kill();self.process.communicate();result=dict(valid=False,reason='worker_timeout')
            except TimeoutError:result=dict(valid=False,reason='worker_timeout')
            except (OSError,ValueError,IndexError,InterruptedError):pass
            finally:
                with self.lock:self.process=None
                if self.cancelled.is_set():result=dict(valid=False,reason='cancelled')
                try:self.results.put_nowait((result,metadata))
                except queue.Full:pass
        self.thread=threading.Thread(target=run,daemon=True,name='walker-registration');self.thread.start();return True
    def take(self):
        try:return self.results.get_nowait()
        except queue.Empty:return None
    def cancel(self):
        self.cancelled.set()
        with self.lock:
            if self.process and self.process.poll() is None:self.process.terminate()
    def join(self,seconds=2):
        if self.thread:self.thread.join(seconds)
