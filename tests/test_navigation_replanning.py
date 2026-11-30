import importlib.util
import math
import unittest
from test_navigation_core import profile


class ReplanningTest(unittest.TestCase):
    def module(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_navigation.replanning'),'replanning policy is absent')
        from walker_navigation import replanning
        return replanning

    def test_persistent_block_requests_bounded_replan_and_keeps_final_goal(self):
        policy=self.module().ReplanPolicy();goal=(3.,2.,1.)
        self.assertFalse(policy.update(10.,blocked=True))
        self.assertTrue(policy.update(11.1,blocked=True))
        self.assertFalse(policy.update(11.2,blocked=True))
        self.assertTrue(policy.update(13.2,blocked=True))
        self.assertFalse(policy.update(13.3,blocked=False))
        self.assertFalse(policy.update(14.,blocked=True))
        self.assertEqual(goal,(3.,2.,1.))

    def test_live_overlay_is_transformed_and_does_not_erase_static_or_unknown(self):
        overlay=self.module().overlay_recent
        prior=dict(width=5,height=5,resolution=1.,origin=[0.,0.],cells=bytes([100,255]+[0]*23))
        live=dict(width=1,height=1,resolution=1.,origin=[0.,0.],cells=bytes([100]))
        result=overlay(prior,live,[3.,1.,math.pi/2])
        self.assertEqual(result['cells'][1*5+2],100)
        self.assertEqual(result['cells'][:2],bytes([100,255]));self.assertEqual(prior['cells'][7],0)
        self.assertEqual(overlay(prior,dict(live,cells=bytes([0])),[3.,1.,math.pi/2])['cells'],prior['cells'])

    def test_arrival_requires_position_and_heading(self):
        arrived=self.module().arrived;m=profile()['motion']
        self.assertTrue(arrived([1.,2.,math.pi],[1.04,2.,-math.pi],m))
        self.assertFalse(arrived([1.,2.,0.],[1.,2.,.4],m))
        self.assertFalse(arrived([1.,2.,0.],[1.3,2.,0.],m))

    def test_outside_obstacles_do_not_resize_or_modify_map(self):
        prior=dict(width=5,height=5,resolution=1.,origin=[0.,0.],cells=bytes([100,255]+[0]*23))
        live=dict(width=1,height=1,resolution=1.,origin=[0.,0.],cells=bytes([100]))
        for transform in ([-8.,1.,0.],[8.,1.,0.],[1.,-8.,0.],[1.,8.,0.]):
            self.assertEqual(self.module().overlay_recent(prior,live,transform)['cells'],prior['cells'])


if __name__=='__main__':unittest.main()
