import importlib
from pathlib import Path
import sys
import tempfile
import time
import unittest
import threading
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/walker_localization'))

class WorkerTests(unittest.TestCase):
    def test_pending_preparation_does_not_block_receiver_and_can_be_cancelled(self):
        Worker=importlib.import_module('walker_localization.worker').Worker
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);entered=threading.Event();release=threading.Event()
            def prepare():
                entered.set();release.wait(2);return b'pcd'
            worker=Worker('/bin/false',root/'work',timeout=2)
            try:
                started=time.monotonic()
                try:worker.start(prepare,root/'reference','',None,3,{'generation':8})
                except TypeError:self.fail('Submap preparation is still required on the ROS receiver thread')
                self.assertLess(time.monotonic()-started,.2,'source preparation blocked the caller')
                self.assertTrue(entered.wait(1));self.assertTrue(worker.busy)
                worker.cancel();release.set();worker.join(2)
                result,metadata=worker.take()
                self.assertEqual(result['reason'],'cancelled')
                self.assertFalse(worker.busy);self.assertIsNone(worker.pid)
                self.assertEqual(metadata['generation'],8)
            finally:release.set();worker.cancel();worker.join(2)

    def test_cancel_reaps_owned_child_and_marks_result(self):
        self.assertTrue((ROOT/'src/walker_localization/walker_localization/worker.py').exists(),'cancellable worker missing')
        Worker=importlib.import_module('walker_localization.worker').Worker
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);exe=root/'slow'
            exe.write_text('#!/usr/bin/env python3\nimport time\ntime.sleep(20)\n')
            exe.chmod(0o700)
            worker=Worker(exe,root/'work',timeout=30)
            worker.start(b'pcd',root/'ref.pcd','',None,3,dict(generation=7))
            deadline=time.monotonic()+2
            while worker.pid is None and time.monotonic()<deadline:time.sleep(.01)
            self.assertIsNotNone(worker.pid)
            worker.cancel();worker.join(2)
            self.assertFalse(worker.busy)
            result,metadata=worker.take()
            self.assertFalse(result['valid']);self.assertEqual(result['reason'],'cancelled')
            self.assertEqual(metadata['generation'],7)

    def test_worker_limits_omp_threads_and_lowers_nice(self):
        Worker=importlib.import_module('walker_localization.worker').Worker
        import os
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);exe=root/'inspect_env'
            exe.write_text('#!/usr/bin/env python3\nimport json, os\nprint(json.dumps({"valid": True, "omp": os.environ.get("OMP_NUM_THREADS"), "nice": os.nice(0)}))\n')
            exe.chmod(0o700)
            worker=Worker(exe,root/'work',timeout=5)
            worker.start(b'pcd',root/'ref.pcd','',None,1,dict(generation=1))
            worker.join(3)
            result,_=worker.take()
            self.assertTrue(result['valid'])
            self.assertEqual(result['omp'],'1')
            self.assertGreaterEqual(result['nice'],min(19,os.nice(0)+15))

if __name__=='__main__':unittest.main()
