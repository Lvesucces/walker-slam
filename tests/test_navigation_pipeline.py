import base64
import importlib.util
import math
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/walker_navigation'))
from test_navigation_core import profile
from walker_navigation.geometry import validate_profile


class NavigationPipelineTest(unittest.TestCase):
    def pipeline(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_navigation.pipeline'),'runtime grid assembly is absent')
        from walker_navigation import pipeline
        return pipeline
    def test_height_projection_preserves_edits_and_cannot_clear_live_obstacle(self):
        p=self.pipeline();config=profile();config['ground']['prior_z']=0.
        grid=dict(width=4,height=4,resolution=.5,origin=[-1.,-1.,0.],cells=bytes([0]*16))
        base=bytearray(16);base[10]=100
        # Cell 10 was explicitly erased. Cell 11 has a newly projected tall obstacle.
        projected=p.prior_grid(grid,bytes(base),[(.1,.1,1.5),(.7,.1,1.5),(.1,-.7,3.)],config)
        self.assertEqual(projected['cells'][10],0);self.assertEqual(projected['cells'][11],100)
        live=p.merge_observation(projected,bytearray([100 if i==10 else 0 for i in range(16)]))
        self.assertEqual(live['cells'][10],100)
    def test_local_grid_uses_all_overlapped_cells_and_retains_unknown(self):
        p=self.pipeline();source=dict(width=4,height=4,resolution=.5,origin=[-1.,-1.,0.],cells=bytearray(16))
        source['cells'][10]=100;source['cells'][15]=255
        result=p.resample_prior(source,[-1,-1],4,.5,[0,0,0])
        self.assertEqual(result['cells'][10],100);self.assertEqual(result['cells'][15],255)
        result=p.resample_prior(source,[-2,-2],4,.5,[0,0,0]);self.assertEqual(result['cells'][0],255)
    def test_window_must_cover_full_rig_and_preview_horizon(self):
        config=profile();config['observation']=dict(window_m=1.)
        with self.assertRaises(ValueError):validate_profile(config)
    def test_local_reference_path_starts_near_actual_pose_not_old_start(self):
        p=self.pipeline();path=[[i*.1,0.,0.] for i in range(101)]
        out=p.local_reference(path,[5.,0.,0.],[0.,0.,0.],2.)
        self.assertGreaterEqual(out[0][0],4.8);self.assertLessEqual(out[-1][0],7.1)
    def test_vectorized_costmap_matches_conservative_reference(self):
        if importlib.util.find_spec('numpy') is None:self.skipTest('NumPy runtime test runs on robot')
        p=self.pipeline();source=dict(width=4,height=4,resolution=.5,origin=[-1.,-1.,0.],cells=bytes([0,0,100,0,0,255,0,0,0,100,0,0,0,0,0,0]))
        for yaw in (0.,.3,math.pi/2):
            args=(source,[-1.,-1.],8,.25,[.1,.2,yaw])
            self.assertEqual(p.resample_prior(*args)['cells'],p.fast_resample_prior(*args)['cells'])


if __name__=='__main__':unittest.main()
