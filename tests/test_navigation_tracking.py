import importlib.util
import math
import unittest
from test_navigation_core import profile
from walker_navigation.state import PreviewState


class TrackingTest(unittest.TestCase):
    def tracking(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_navigation.tracking'), 'measured-motion adapter is absent')
        from walker_navigation import tracking
        return tracking

    def history(self,v=0.,side=0.,yaw_rate=0.,jitter=False):
        return [dict(stamp=10+i*.1,position=[v*i*.1+(0.002*(-1)**i if jitter else 0.),side*i*.1+(0.002*(-1)**i if jitter else 0.),0.],yaw=yaw_rate*i*.1) for i in range(6)]

    def test_stationary_jitter_is_not_sideways_motion(self):
        got=self.tracking().observed_velocity(self.history(jitter=True),10.5,profile()['motion'])
        self.assertTrue(got['compatible']);self.assertEqual(got['velocity'],[0.,0.])

    def test_real_sideways_reverse_and_stale_motion_are_rejected(self):
        module=self.tracking()
        for history,now in ((self.history(side=.08),10.5),(self.history(v=-.08),10.5),(self.history(),11.2)):
            self.assertFalse(module.observed_velocity(history,now,profile()['motion'])['compatible'])
        forward=module.observed_velocity(self.history(v=.15),10.5,profile()['motion'])
        self.assertTrue(forward['compatible']);self.assertAlmostEqual(forward['velocity'][0],.15)

    def test_minor_reverse_within_stationary_scatter_holds_without_authorizing_a_velocity(self):
        module=self.tracking()
        observer=module.MotionEstimate()
        def estimate(at, speed):
            history=self.history(v=speed)
            for p in history:p['stamp']+=at-10.5
            return observer.update(history,at,profile()['motion'])
        for at in (10.5,10.7,10.9):
            value=estimate(at,-.023)
            self.assertIsNone(value['velocity'])
            self.assertFalse(value['compatible'])
            self.assertEqual(value['reason'],module.REVERSE_RECHECK)
        self.assertFalse(estimate(11.10,-.023)['compatible'])
        self.assertIsNotNone(estimate(11.20,-.023)['velocity'])
        self.assertTrue(estimate(11.30,.04)['compatible'])
        self.assertIsNone(estimate(11.40,-.023)['velocity'])
        for h in [self.history(v=-.08),self.history(v=-.023,side=.08),self.history(v=-.023,yaw_rate=.1)]:
            val=module.MotionEstimate().update(h,10.5,profile()['motion'])
            self.assertFalse(val['compatible'])
            self.assertIsNotNone(val['velocity'])
        wide=self.history(v=-.023);wide[2]['position'][1]=.04
        self.assertIsNotNone(module.MotionEstimate().update(wide,10.5,profile()['motion'])['velocity'])

    def test_correction_gate_accounts_for_tail_rotation(self):
        compatible=self.tracking().transform_compatible
        self.assertTrue(compatible([0,0,0],[.001,0,.001],1.5,.05))
        self.assertFalse(compatible([0,0,0],[0,0,.1],1.5,.05))
        self.assertFalse(compatible([0,0,0],[.03,0,0],1.5,.05))

    def test_map_based_prediction_is_distinct_from_full_observation_and_execution(self):
        s=PreviewState(profile());s.bind(dict(goal_id='g'));s.observe(10,10,10,True)
        token=s.begin('local',10)
        self.assertTrue(s.finish(token,10.05,dict(local_trajectory_valid=True,coverage_sufficient=False,preview_basis='map_plus_recent_points',state='preview_ready')))
        got=s.snapshot(10.05)
        self.assertTrue(got['local_trajectory_valid']);self.assertFalse(got['coverage_sufficient']);self.assertFalse(got['execution_available'])
        self.assertFalse(s.snapshot(11.01)['local_trajectory_valid'])


if __name__=='__main__':unittest.main()
