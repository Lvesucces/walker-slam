import importlib.util
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/walker_navigation'))
from test_navigation_core import profile
from walker_navigation.geometry import validate_profile


@unittest.skipUnless(importlib.util.find_spec('numpy'),'NumPy integration runs on robot')
class LiveVolumeTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_navigation.live_observation'),'live volume assembly is absent')
        from walker_navigation.live_observation import LiveVolume
        self.cls=LiveVolume
    def test_moving_window_retains_obstacle_without_fake_free_evidence(self):
        import numpy as np
        p=profile();p['ground']['local_z']=0.;v=self.cls(validate_profile(p)['config'])
        pose=dict(position=[0,0,0],rotation=[0,0,0,1],yaw=0.)
        v.update(np.array([[1.,0.,1.]]),pose,10.,1)
        pose['position']=[.3,0,0];v.update(np.empty((0,3)),pose,10.1,2)
        cell=v.grid.cell([1.,0.,1.]);self.assertEqual(v.grid.value(cell,10.1),100)
        occupied,coverage=v.projected(10.1,pose)
        self.assertTrue(any(occupied));self.assertFalse(any(coverage))
    def test_measured_solid_box_does_not_exempt_empty_rig_envelope(self):
        import numpy as np
        p=profile();p['ground']['local_z']=0.
        p['geometry']['self_boxes']=[dict(min=[-.2,-.2,-.1],max=[.2,.2,2.1],verified=True)]
        v=self.cls(validate_profile(p)['config']);pose=dict(position=[0,0,0],rotation=[0,0,0,1],yaw=0.)
        v.update(np.array([[0.,0.,1.]]),pose,10.,1)
        occupied,coverage=v.projected(10.,pose);n=v.grid.shape[0];cx,cy,_=v.grid.cell([.05,.05,1.])
        self.assertEqual(occupied[cy*n+cx],0);self.assertTrue(coverage[cy*n+cx])
        x,y,_=v.grid.cell([-.7,0.,1.]);self.assertFalse(coverage[y*n+x])
    def test_angular_error_budget_excludes_long_rays_from_clearing(self):
        import numpy as np
        p=profile();p['ground']['local_z']=0.;p['observation']=dict(rays_validated=True,position_error_bound=.01,max_rotation_residual=.01,validation_id='synthetic-fixture')
        v=self.cls(validate_profile(p)['config']);pose=dict(position=[0,0,0],rotation=[0,0,0,1],yaw=0.)
        v.update(np.empty((0,3)),pose,10.,1)
        rays=[([-.95,.05,.575],[10.05,.05,.575]),([-.95,1.05,.575],[1.05,1.05,.575])]
        v.timed_rays(rays,pose,10.,1);v.timed_rays(rays,pose,10.1,2)
        self.assertEqual(v.grid.value(v.grid.cell([.05,.05,.575]),10.1),255)
        self.assertEqual(v.grid.value(v.grid.cell([.05,1.05,.575]),10.1),0)

    def test_recent_preview_retires_dynamic_mark_without_claiming_free_or_erasing_history(self):
        import numpy as np
        from walker_navigation.pipeline import merge_observation
        p=profile();p['ground']['local_z']=0.;v=self.cls(validate_profile(p)['config'])
        pose=dict(position=[0,0,0],rotation=[0,0,0,1],yaw=0.)
        v.update(np.array([[1.,0.,1.]]),pose,10.,1)
        self.assertTrue(hasattr(v,'preview_projected'),'preview obstacle persistence is absent')
        recent=v.preview_projected(10.2,pose);self.assertTrue(any(recent))
        expired=v.preview_projected(11.1,pose);self.assertFalse(any(expired))
        self.assertFalse(any(v.projected(11.1,pose)[1]))
        self.assertEqual(v.grid.value(v.grid.cell([1.,0.,1.]),11.1),100)
        prior=bytes([100,255]+[0]*(len(expired)-2));g=dict(cells=prior)
        self.assertEqual(merge_observation(g,expired)['cells'],prior)
        v.update(np.array([[1.,0.,1.]]),pose,11.1,2)
        self.assertTrue(any(v.preview_projected(11.1,pose)))


if __name__=='__main__':unittest.main()
