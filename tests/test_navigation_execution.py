import importlib.util
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/walker_navigation'))


class ProposalTests(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(importlib.util.find_spec('walker_navigation.execution'))
        from walker_navigation.execution import build_sample
        self.build=build_sample
        self.status=dict(state='preview_ready',path_valid=True,local_trajectory_valid=True,profile_hash='p',nav_session_id='n',goal_id='g')
        self.session=dict(self.status,desired='preview',goal=dict(x=1,y=0,yaw=0))
        self.kw=dict(status=self.status,session=self.session,now=10.,proposal=dict(id='job',at=9.95,input_stamp=9.8,control=[.1,.02],epoch=1),epoch=1,pose=[0,0,0],path=[[0,0,0],[1,0,0]],fresh=True)

    def test_only_accepted_current_result_exports_first_control_with_original_expiry(self):
        out=self.build(**self.kw)
        self.assertTrue(out['valid']);self.assertEqual(out['control'],[.1,.02]);self.assertEqual(out['sample_id'],'job')
        self.assertAlmostEqual(out['expires_at'],10.8)
        self.kw['now']=10.4
        self.assertEqual(self.build(**self.kw)['expires_at'],out['expires_at'])

    def test_invalid_or_stale_result_is_not_revived_by_fresh_status(self):
        for changes in [dict(now=10.81),dict(fresh=False),dict(epoch=2),dict(proposal=None),dict(status={**self.status,'local_trajectory_valid':False}),dict(session={**self.session,'desired':'paused'})]:
            with self.subTest(changes=changes):self.assertFalse(self.build(**{**self.kw,**changes})['valid'])

    def test_waitable_flag_distinguishes_replan_from_hard_block(self):
        replan=self.build(**{**self.kw,'status':{**self.status,'state':'planning','path_valid':False,'local_trajectory_valid':False,'reason':'定位修正超过预览容差，重新规划'}})
        self.assertFalse(replan['valid']);self.assertTrue(replan['waitable'])
        blocked=self.build(**{**self.kw,'status':{**self.status,'state':'preview_blocked','local_trajectory_valid':False,'reason':'当前障碍复核未通过'}})
        self.assertFalse(blocked['valid']);self.assertFalse(blocked['waitable'])
        bad_ctrl=self.build(**{**self.kw,'proposal':{**self.kw['proposal'],'control':[-.05,0.]}})
        self.assertFalse(bad_ctrl['valid']);self.assertFalse(bad_ctrl['waitable'])

    def test_arrival_needs_current_pose_and_fresh_inputs(self):
        self.kw['status']={**self.status,'state':'goal_reached','local_trajectory_valid':False}
        self.assertTrue(self.build(**self.kw)['arrived'])
        self.assertFalse(self.build(**{**self.kw,'fresh':False})['arrived'])

    def test_nonfinite_or_reverse_control_is_rejected(self):
        for values in [[float('nan'),0],[float('inf'),0],[-.01,0],[True,0],[0,False]]:
            self.kw['proposal']['control']=values
            self.assertFalse(self.build(**self.kw)['valid'])

    def test_float32_boundary_and_configured_planner_speeds_pass(self):
        import struct
        f32_015=struct.unpack('f',struct.pack('f',.15))[0]
        for values in ([f32_015,0.],[f32_015,f32_015],[f32_015,-f32_015],[.25,.25]):
            with self.subTest(values=values):
                self.kw['proposal']['control']=values
                out=self.build(**self.kw)
                self.assertTrue(out['valid'],out)
                self.assertEqual(out['control'],values)

    def test_invalid_control_explains_expiry_instead_of_old_success_reason(self):
        self.kw['status']['reason']='地图与近期障碍检查通过'
        out=self.build(**{**self.kw,'now':10.81})
        self.assertFalse(out['valid']);self.assertIn('过期',out['reason']);self.assertTrue(out['waitable'])
        out=self.build(**{**self.kw,'proposal':None})
        self.assertFalse(out['valid']);self.assertIn('控制',out['reason']);self.assertTrue(out['waitable'])

    def test_control_lease_is_bounded_by_original_observation(self):
        self.kw['proposal']['input_stamp']=9.1
        self.assertAlmostEqual(self.build(**self.kw)['expires_at'],10.1)
        out=self.build(**{**self.kw,'now':10.11})
        self.assertFalse(out['valid']);self.assertIn('过期',out['reason'])

    def test_select_control_promotes_accelerating_startup_while_preserving_curvature_and_braking(self):
        from walker_navigation.execution import select_control
        motion=dict(max_speed=.15,max_yaw_rate=.2,min_turning_radius=1.)
        # Accelerating startup from v_obs=0 (0.01 -> 0.15) promotes speed along same curvature.
        accel=[[min(.15,.01*(i+1)),-min(.15,.01*(i+1))*.73] for i in range(15)]
        vx,wz=select_control(accel,motion)
        self.assertAlmostEqual(vx,.15,places=6)
        self.assertAlmostEqual(wz/vx,-.73,places=6)
        # Sharp turn respects max_yaw_rate while keeping exact curvature.
        sharp=[[min(.15,.01*(i+1)),min(.15,.01*(i+1))*1.0] for i in range(15)]
        vx2,wz2=select_control(sharp,motion)
        self.assertAlmostEqual(vx2,.15,places=6)
        self.assertAlmostEqual(wz2,.15,places=6)
        # Braking near goal returns controls[0] untouched.
        brake=[[.08,0.],[.06,0.],[.04,0.],[.02,0.],[0.,0.]]
        self.assertEqual(select_control(brake,motion),[.08,0.])
        # Explicit zero stop stays zero.
        self.assertEqual(select_control([[0.,0.],[.01,0.],[.02,0.]],motion),[0.,0.])


if __name__=='__main__':unittest.main()
