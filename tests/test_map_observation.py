"""Display projection is independent from body calibration and planning evidence."""
import copy
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/walker_navigation'))
from test_navigation_core import profile
from walker_navigation.geometry import validate_profile


class MapObservationTest(unittest.TestCase):
    def test_prior_floor_full_transform_expiry_and_no_profile_mutation(self):
        import numpy as np
        from walker_navigation.map_observation import MapObservation
        p=profile();p['ground']=dict(local_z=-1.7,prior_z=-1.9,tolerance=.025,obstacle_min_height=.1)
        p=validate_profile(p)['config'];original=copy.deepcopy(p)
        view=MapObservation(p)
        # Actual local floor differs from the old body calibration. Use the
        # reference-map floor AFTER the full localization transform instead.
        t=dict(position=[1.,2.,-.4],rotation=[0.,0.,2**-.5,2**-.5])
        base=dict(position=[0.,0.,-1.5],rotation=[0.,0.,0.,1.])
        view.update(np.array([[1.,0.,-1.5],[1.,0.,-.5]]),base,t,10.,10000000000)
        grid=view.projected(10.2);self.assertEqual(sum(v==100 for v in grid['cells']),1)
        x=int((1.-grid['origin'][0])/grid['resolution']);y=int((3.-grid['origin'][1])/grid['resolution'])
        self.assertEqual(grid['cells'][y*grid['width']+x],100)
        self.assertTrue(view.fresh(10.2,True))
        self.assertTrue(view.fresh(11.0,True))
        self.assertFalse(view.fresh(11.01,True))
        self.assertFalse(view.fresh(10.2,False))
        self.assertFalse(view.fresh(9.8,True));self.assertFalse(any(view.projected(11.1)['cells']))
        self.assertEqual(p,original)
        view.reset();self.assertFalse(view.fresh(10.2,True));self.assertIsNone(view.volume.grid)


if __name__=='__main__':unittest.main()
