import importlib
from pathlib import Path
import sys
import unittest

PACKAGE=Path(__file__).resolve().parents[1]/'src/walker_localization'
sys.path.insert(0,str(PACKAGE))
IDENTITY=[1.,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]

class TrackerTests(unittest.TestCase):
    def setUp(self):
        self.assertTrue((PACKAGE/'walker_localization/core.py').exists(),'tracker not implemented')
        self.core=importlib.import_module('walker_localization.core')
    def result(self):return dict(valid=True,ambiguous=False,transform=IDENTITY,overlap=.9,rmse=.05,gap=.3,reason='accepted')
    def test_transform_composition_and_quaternion(self):
        # 90-degree map correction rotates local +x onto prior +y.
        a=[0,-1,0,2,1,0,0,3,0,0,1,0,0,0,0,1]
        b=IDENTITY.copy();b[3]=4
        self.assertEqual(self.core.multiply(a,b)[3:12:4],[2,7,0])
        q=self.core.quaternion(a)
        self.assertAlmostEqual(q[2],2**-.5);self.assertAlmostEqual(q[3],2**-.5)
    def test_requires_three_distinct_consistent_windows(self):
        t=self.core.Tracker();t.observe(1,'epoch',0)
        for now in (0.,.1,.2):t.accept(self.result(),1,t.generation,now,0.)
        self.assertFalse(t.status(.2)['valid'])
        for stamp,now in ((2,.3),(3,.4)):
            t.observe(stamp,'epoch',now);t.accept(self.result(),stamp,t.generation,now,now)
        self.assertTrue(t.status(.4)['valid'])
    def test_old_generation_stale_or_ambiguous_result_never_anchors(self):
        t=self.core.Tracker();t.observe(1,'epoch',0);generation=t.generation
        t.invalidate('reset')
        self.assertFalse(t.accept(self.result(),2,generation,1.,.5))
        self.assertFalse(t.accept(self.result(),3,t.generation,20.,0.))
        r=self.result();r['ambiguous']=True
        self.assertFalse(t.accept(r,4,t.generation,20.,20.))
        self.assertFalse(t.status(20.)['valid'])
    def test_slow_global_confirmation_waits_for_fresh_fit_before_publishing(self):
        t=self.core.Tracker()
        for stamp in range(1,211):
            now=stamp*.1;t.observe(stamp,'epoch',now)
            if stamp%70==0:t.accept(self.result(),stamp-69,t.generation,now,now-7.)
        self.assertEqual(t.confirmed,3)
        self.assertFalse(t.status(21.)['valid'],'an almost expired global fit must not become current pose')
        t.observe(212,'epoch',21.3)
        self.assertTrue(t.accept(self.result(),212,t.generation,21.3,21.1))
        self.assertTrue(t.status(21.3)['valid'])
        self.assertLess(t.status(21.3)['correction_age'],.3)
    def test_input_gap_and_epoch_change_revoke_anchor(self):
        t=self.core.Tracker()
        for stamp in (1,2,3):
            t.observe(stamp,'epoch',stamp*.1);t.accept(self.result(),stamp,t.generation,stamp*.1,stamp*.1)
        self.assertTrue(t.status(.3)['valid'])
        self.assertFalse(t.status(2.)['valid'])
        self.assertEqual(t.status(2.)['state'],'lost')
        generation=t.generation;t.observe(4,'new-epoch',2.1)
        self.assertGreater(t.generation,generation);self.assertIsNone(t.transform)
    def test_malformed_rigid_transform_is_rejected(self):
        t=self.core.Tracker();t.observe(1,'epoch',0)
        r=self.result();r['transform']=IDENTITY.copy();r['transform'][0]=2
        self.assertFalse(t.accept(r,1,t.generation,0.,0.))

if __name__=='__main__':unittest.main()
