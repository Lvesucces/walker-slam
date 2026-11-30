import copy
import importlib.util
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/walker_navigation'))
SPEC=importlib.util.find_spec('walker_navigation')
if SPEC:
    from walker_navigation.geometry import validate_profile,footprint,check_sweep,motion_valid,compose_pose,obstacle_height_bounds
    from walker_navigation.state import PreviewState
    from walker_navigation.observations import ObservationGrid,reconstruct_rays


def profile():
    # Synthetic fixture only. These are NOT physical robot dimensions.
    return dict(schema=1,geometry=dict(vertices=[[.5,.5],[-1,0],[.5,-.5]],z_min=.05,z_max=2.,margin=0.,self_boxes=[]),
        imu_to_base=dict(translation=[0,0,-1.],rotation=[0,0,0,1]),ground=dict(local_z=-1.,prior_z=-1.,tolerance=.025),
        motion=dict(model='forward_arc',min_turning_radius=.5,max_speed=.3,max_yaw_rate=.5,max_acceleration=.2,max_yaw_acceleration=.5,goal_position_tolerance=.1,goal_yaw_tolerance=.1))


def grid():
    return dict(width=40,height=40,resolution=.1,origin=[-2.,-2.,0.],cells=bytearray(1600))


class NavigationGeometryTest(unittest.TestCase):
    def setUp(self):self.assertIsNotNone(SPEC,'navigation geometry/state/observation core absent')

    def test_unknown_physical_dimensions_do_not_receive_defaults(self):
        p=validate_profile(dict(schema=1,geometry=None,imu_to_base=None,ground=None,motion=None))
        self.assertEqual(p['state'],'geometry_unconfigured');self.assertIn('geometry',p['missing'])
        self.assertIsNone(p['config']['geometry'])
        p=validate_profile(profile());self.assertEqual(p['state'],'configured')
        for bad in (float('nan'),-1):
            p=profile();p['geometry']['margin']=bad
            with self.assertRaises(ValueError):validate_profile(p)

    def test_convex_margin_expands_rear_tip_and_front_edge(self):
        p=profile();p['geometry']['margin']=.1;vertices=footprint(p)
        self.assertGreaterEqual(max(v[0] for v in vertices),.599)
        self.assertLessEqual(min(v[0] for v in vertices),-1.31)

    def test_zero_planar_margin_preserves_grid_and_height_checks(self):
        configured = profile()
        configured['geometry'].update(
            vertices=[[.24, .24], [-.24, .24], [-.24, -.24], [.24, -.24]],
            margin=.1,
        )
        cells = bytearray(40 * 40)
        costmap = dict(width=40, height=40, resolution=.05, origin=[-1., -1., 0.], cells=cells)
        start = [(0., 0., 0.)]
        cells[26 * 40 + 20] = 100  # Near edge is 0.30 m from the centre.
        self.assertFalse(check_sweep(start, costmap, configured)['valid'])

        configured['geometry']['planar_margin'] = 0.
        preview = validate_profile(configured)['config']
        self.assertTrue(check_sweep(start, costmap, preview)['valid'])
        self.assertAlmostEqual(obstacle_height_bounds(preview, 'local')[1], 1.125)

        cells[25 * 40 + 20] = 100  # Outside the body, inside the half-cell allowance.
        self.assertFalse(check_sweep(start, costmap, preview)['valid'])

    def test_filled_interior_unknown_and_edge_are_all_checked(self):
        p=profile();g=grid();self.assertTrue(check_sweep([(0,0,0)],g,p)['valid'])
        for occupancy in (100,255):
            g=grid();g['cells'][20*40+21]=occupancy
            self.assertFalse(check_sweep([(0,0,0)],g,p)['valid'])
        self.assertFalse(check_sweep([(-1.8,0,0)],grid(),p)['valid'])

    def test_rotating_tail_hits_between_endpoint_poses(self):
        p=profile();g=grid();g['cells'][13*40+13]=100
        self.assertTrue(check_sweep([(0,0,0)],g,p)['valid'])
        self.assertTrue(check_sweep([(0,0,math.pi/2)],g,p)['valid'])
        self.assertFalse(check_sweep([(0,0,0),(0,0,math.pi/2)],g,p)['valid'])

    def test_narrow_passage_rejects_wide_front_despite_free_centerline(self):
        g=grid();g['cells'][23*40+32]=100
        self.assertEqual(g['cells'][20*40+30],0)
        self.assertFalse(check_sweep([(1,0,0)],g,profile())['valid'])

    def test_reverse_sideways_in_place_and_tight_curves_are_forbidden(self):
        p=profile()
        self.assertTrue(motion_valid([(0,0,0),(.1,0,0)],p))
        for poses in ([(0,0,0),(-.1,0,0)],[(0,0,0),(0,.1,0)],[(0,0,0),(0,0,.2)],[(0,0,0),(.01,0,.2)]):
            self.assertFalse(motion_valid(poses,p))

    def test_imu_offset_rotates_into_base_pose(self):
        pose=dict(position=[1,2,3],rotation=[0,0,math.sin(math.pi/4),math.cos(math.pi/4)])
        out=compose_pose(pose,dict(translation=[1,0,-1],rotation=[0,0,0,1]))
        for got,want in zip(out['position'],[1,3,2]):self.assertAlmostEqual(got,want)
        self.assertAlmostEqual(out['yaw'],math.pi/2)

    def test_stale_data_and_new_goal_reject_old_results(self):
        state=PreviewState(profile())
        bind=dict(base_map_id='123-456',base_fingerprint='a'*64,nav_revision='base',session_id='s1',generation=0,goal_id='g1')
        state.bind(bind);state.observe(10,10,10,True);token=state.begin('global',10)
        state.bind(dict(bind,goal_id='g2'))
        self.assertFalse(state.finish(token,10.1,dict(path_valid=True)))
        state.observe(11,11,11,True);token=state.begin('global',11)
        self.assertTrue(state.finish(token,11.1,dict(path_valid=True)))
        self.assertTrue(state.snapshot(11.1)['path_valid'])
        self.assertFalse(state.snapshot(12.01)['path_valid'])
        self.assertFalse(state.snapshot(12)['execution_available'])
        state.observe(1,1,1,True)
        self.assertFalse(state.finish(token,1.1,dict(path_valid=True)))

    def test_unconfigured_profile_never_starts_computation(self):
        state=PreviewState(dict(schema=1,geometry=None,imu_to_base=None,ground=None,motion=None))
        state.observe(10,10,10,True)
        self.assertIsNone(state.begin('global',10));self.assertEqual(state.snapshot(10)['state'],'geometry_unconfigured')

    def test_fresh_input_after_stale_period_does_not_resurrect_old_path(self):
        state=PreviewState(profile());state.bind(dict(goal_id='g1'))
        state.observe(10,10,10,True);token=state.begin('global',10)
        self.assertTrue(state.finish(token,10.1,dict(path_valid=True)))
        self.assertFalse(state.snapshot(11.01)['path_valid'])
        state.observe(12,12,12,True)
        self.assertFalse(state.snapshot(12)['path_valid'])
    def test_late_local_calculation_invalidates_previous_prediction(self):
        state=PreviewState(profile());state.bind(dict(goal_id='g1'));state.observe(10,10,10,True)
        first=state.begin('local',10);self.assertTrue(state.finish(first,10.01,dict(coverage_sufficient=True,local_trajectory_valid=True,state='preview_ready')))
        second=state.begin('local',10.1)
        self.assertEqual(state.snapshot(10.1)['state'],'preview_ready')
        self.assertFalse(state.finish(second,10.41,dict(coverage_sufficient=True,local_trajectory_valid=True)))
        self.assertFalse(state.snapshot(10.41)['local_trajectory_valid'])

    def test_slow_fresh_result_passes_but_new_input_cannot_freshen_old_job(self):
        state=PreviewState(profile());state.bind(dict(goal_id='g'));state.observe(10.,9.8,9.8,True)
        token=state.begin('local',10.)
        state.observe(10.2,10.1,10.1,True)
        self.assertTrue(state.finish(token,10.2,dict(state='preview_ready',path_valid=True,local_trajectory_valid=True)))
        self.assertAlmostEqual(state.snapshot(10.21)['local_valid_until'],10.8)
        self.assertFalse(state.snapshot(10.81)['local_trajectory_valid'])
        state.observe(11.,10.1,10.1,True);token=state.begin('local',11.)
        state.observe(11.2,11.2,11.2,True)
        self.assertFalse(state.finish(token,11.2,dict(local_trajectory_valid=True)))
        self.assertIn('本轮',state.reason)

    def test_one_second_input_budget_bounds_control_lease_to_original_observation(self):
        state=PreviewState(profile());state.bind(dict(goal_id='g'))
        state.observe(10.,9.423,9.423,True)
        token=state.begin('local',10.)
        self.assertIsNotNone(token)
        self.assertTrue(state.finish(token,10.1,dict(state='preview_ready',path_valid=True,local_trajectory_valid=True)))
        self.assertTrue(state.snapshot(10.422)['local_trajectory_valid'])
        self.assertFalse(state.snapshot(10.424)['local_trajectory_valid'])
        self.assertTrue(state.fresh(10.422))
        self.assertFalse(state.fresh(10.424))

    def test_confirmed_current_collision_outlives_a_slow_calculation(self):
        state=PreviewState(profile());state.bind(dict(goal_id='g'));state.observe(10.,10.,10.,True)
        token=state.begin('local',10.);epoch=state.epoch
        state.observe(10.31,10.3,10.3,True)
        blocked=dict(state='preview_blocked',reason='当前障碍复核未通过',path_valid=True,local_trajectory_valid=False)
        self.assertTrue(state.finish(token,10.31,blocked,current_sweep_blocked=True))
        snapshot=state.snapshot(10.31)
        self.assertEqual(snapshot['state'],'preview_blocked')
        self.assertFalse(snapshot['local_trajectory_valid'])
        self.assertGreater(state.epoch,epoch)
        self.assertFalse(state.finish(token,10.32,blocked,current_sweep_blocked=True))

    def test_expired_prediction_cannot_keep_ready_label_or_coverage(self):
        state=PreviewState(profile());state.bind(dict(goal_id='g1'));state.observe(10,10,10,True)
        token=state.begin('local',10)
        state.finish(token,10.01,dict(state='preview_ready',path_valid=True,local_trajectory_valid=True,coverage_sufficient=True,reason='checks passed'))
        self.assertAlmostEqual(state.snapshot(10.1)['local_valid_until'],11.0)
        state.observe(10.5,10.5,10.5,True)
        state.observe(11.05,11.05,11.05,True)
        expired=state.snapshot(11.05)
        self.assertTrue(expired['path_valid'])
        self.assertFalse(expired['local_trajectory_valid']);self.assertFalse(expired['coverage_sufficient'])
        self.assertEqual(expired['state'],'preview_stale');self.assertIn('过期',expired['reason'])


class NavigationObservationTest(unittest.TestCase):
    def setUp(self):self.assertIsNotNone(SPEC,'navigation geometry/state/observation core absent')

    def test_mark_only_never_clears_or_declares_unobserved_space_free(self):
        obs=ObservationGrid([0,0,0],[4,2,3],1,ttl=.5)
        obs.mark([(1.5,.5,2.5)],10,1)
        self.assertEqual(obs.value((1,0,2),10),100)
        obs.mark([],10.1,2)
        self.assertEqual(obs.value((1,0,2),10.1),100)
        self.assertEqual(obs.value((0,0,0),10.1),255)
        self.assertFalse(obs.covered([(1,0,2)],11))

    def test_floor_ray_cannot_clear_high_beam_and_two_scans_clear_only_traversed_voxels(self):
        obs=ObservationGrid([0,0,0],[5,1,3],1,ttl=1.)
        obs.mark([(1.5,.5,.5),(1.5,.5,2.5)],10,1)
        ray=((-1,.5,.5),(4.5,.5,.5))
        obs.rays([ray],10.1,2,validated=True)
        self.assertEqual(obs.value((1,0,0),10.1),100)
        obs.rays([ray],10.2,3,validated=True)
        self.assertEqual(obs.value((1,0,0),10.2),0)
        self.assertEqual(obs.value((1,0,2),10.2),100)
        self.assertTrue(obs.covered([(1,0,0)],10.2))
        self.assertFalse(obs.covered([(1,0,0),(1,0,1)],10.2))

    def test_unvalidated_rays_only_mark_and_repeated_scan_does_not_fake_evidence(self):
        obs=ObservationGrid([0,0,0],[5,1,1],1)
        ray=((-1,.5,.5),(4.5,.5,.5))
        obs.rays([ray],10,1,validated=False)
        self.assertEqual(obs.value((1,0,0),10),255)
        obs.rays([ray],10.1,2,validated=True);obs.rays([ray],10.2,2,validated=True)
        self.assertFalse(obs.covered([(1,0,0)],10.2))

    def test_entity_exemption_does_not_clear_void_or_space_behind_entity(self):
        obs=ObservationGrid([0,0,0],[5,1,1],1)
        box=dict(min=[1,0,0],max=[2,1,1],verified=True)
        ray=((-1,.5,.5),(4.5,.5,.5))
        for scan in (1,2):obs.rays([ray],10+scan*.1,scan,validated=True,self_boxes=[box])
        self.assertTrue(obs.covered([(1,0,0)],10.2,self_boxes=[box]))
        self.assertFalse(obs.covered([(2,0,0)],10.2,self_boxes=[box]))
        self.assertFalse(obs.covered([(1,0,0)],10.2,self_boxes=[dict(box,verified=False)]))

    def test_per_point_origins_require_bracketed_pose_and_imu(self):
        poses=[dict(stamp=0.,position=[0,0,0],rotation=[0,0,0,1]),dict(stamp=1.,position=[1,0,0],rotation=[0,0,0,1])]
        imu=[dict(stamp=0.,gyro=[0,0,0]),dict(stamp=1.,gyro=[0,0,0])]
        transform=dict(translation=[.1,0,0],rotation=[0,0,0,1])
        rays=reconstruct_rays([[1,0,0],[1,0,0]],[.25,.75],poses,imu,transform,max_gap=1.1)
        self.assertAlmostEqual(rays[0][0][0],.35);self.assertAlmostEqual(rays[0][1][0],1.35)
        self.assertAlmostEqual(rays[1][0][0],.85);self.assertAlmostEqual(rays[1][1][0],1.85)
        with self.assertRaises(ValueError):reconstruct_rays([[1,0,0]],[1.1],poses,imu,transform,max_gap=1.1)
        with self.assertRaises(ValueError):reconstruct_rays([[1,0,0]],[.2],poses,[],transform,max_gap=1.1)


if __name__=='__main__':unittest.main()
