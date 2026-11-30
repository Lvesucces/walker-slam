"""Synthetic observed returns, correction messages and clocks for private Nav2 inputs."""
import importlib.util
import json
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/walker_navigation'))

from walker_navigation.geometry import compose_pose, conjugate, rotate, validate_profile
from walker_navigation.live_observation import DirectObstacleGrid, LiveVolume
from walker_navigation.nav2_observations import (
    IDENTITY, Nav2Observations, ReturnSupport, RosOutput, correction_for, measured_twist, rolling_grid)
from walker_navigation.pipeline import to_prior
from test_navigation_core import profile


class Sink:
    def __init__(self):
        self.grids = {}
        self.poses = []

    def grid(self, name, grid, frame, ns):
        self.grids[name] = grid, frame, ns

    def pose(self, base, correction, twist, ns):
        self.poses.append((base, correction, twist, ns))


class BridgeTest(unittest.TestCase):
    def setUp(self):
        cfg = validate_profile(profile())['config']
        cfg['observation'].update(window_m=4., voxel_resolution=.1)
        cfg['geometry'].update(vertices=[[-.12, -.12], [.12, -.12], [.12, .12], [-.12, .12]],
                               z_min=0., z_max=1.)
        cfg['ground'].update(local_z=0., prior_z=0., obstacle_min_height=.1)
        data = bytearray(80*80)
        data[0], data[1] = 255, 100
        grid = dict(width=80, height=80, resolution=.05, origin=[-2., -2., 0.], cells=bytes(data))
        session = dict(nav_session_id='nav', session_id='loc', generation=1, nav_revision='r',
                       base_fingerprint='base', profile_hash='p')
        self.node = SimpleNamespace(
            root=ROOT, profile=cfg, grid=grid, session=session, base_pose=IDENTITY.copy(),
            prior_pose=IDENTITY.copy(), base_history=[], volume=LiveVolume(cfg),
            direct_obstacles=DirectObstacleGrid(cfg, grid), transforms={}, geometry_error=None,
            localization_valid=lambda: True, consumed_ns=None, pose_stamp=None, cloud_stamp=None)
        self.sink = Sink()
        self.bridge = Nav2Observations(self.node, '/replay/nav2', output=self.sink,
                                      confirmation_scans=3, max_hit_gap=.35, global_memory_s=3.)
        self.fan = np.array([[1.7*math.cos(th), 1.7*math.sin(th), 0.] for th in np.linspace(-1.56, 1.56, 721)])
        self.trace = [[0., 0., 0.], [.3, 0., 0.]]

    def feed(self, ts, objects=(), *, fan=True, offset=0., exact=True, before_bridge=None):
        n = self.node
        ns = round(ts*1e9)
        transform = dict(IDENTITY, position=[offset, 0., 0.])
        n.prior_pose = transform
        n.transforms[ns if exact else ns-200_000_000] = transform
        n.consumed_ns = ns
        n.pose_stamp = n.cloud_stamp = ts
        n.base_history.append(dict(n.base_pose, stamp=ts))
        pts = np.array([*(self.fan if fan else []), *objects]).reshape(-1, 3)
        n.volume.update(pts, n.base_pose, ts, ns)
        n.direct_obstacles.update(pts, n.base_pose, transform, n.prior_pose, ts)
        if before_bridge:
            before_bridge(n.volume)
        self.bridge.observe_scan(pts, IDENTITY, ns)
        self.bridge.update(ts)

    def test_missing_transform_stale_clock_and_invalid_session_do_not_renew(self):
        self.feed(10., exact=False)
        self.assertFalse(self.bridge.fresh(10.))
        self.feed(10.2)
        self.assertTrue(self.bridge.fresh(10.3))
        original = self.sink.grids['local_obstacles'][2]
        self.bridge.update(11.3)
        self.assertEqual(original, self.sink.grids['local_obstacles'][2])
        self.assertFalse(self.bridge.check_trajectory(self.trace, 11.3)['valid'])
        self.node.session['generation'] += 1
        self.assertFalse(self.bridge.fresh(10.3))

    def test_hit_requires_distinct_scans_and_expires_independently_of_local(self):
        hits = [(.4, 0., .3)]
        self.feed(20., hits)
        self.bridge.update(20.01)
        self.bridge.update(20.02)
        self.assertNotIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.assertIn(100, self.sink.grids['local_obstacles'][0]['cells'])
        for ts in (20.12, 20.25):
            self.feed(ts, hits)
        self.assertIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.feed(21.45)
        self.assertNotIn(100, self.sink.grids['local_obstacles'][0]['cells'])
        self.assertIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.feed(23.5)
        self.assertNotIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.assertEqual(self.sink.grids['static_map'][0]['cells'][:2], bytes([255, 100]))

    def test_free_space_and_view_support_are_separate(self):
        self.feed(30.)
        out = self.bridge.check_trajectory(self.trace, 30.1)
        self.assertTrue(out['valid'], out)
        self.assertTrue(out['observation_supported'])
        self.assertFalse(out['coverage_sufficient'])
        self.assertEqual(30., out['input_stamp'])
        self.feed(30.2, fan=False)
        self.assertFalse(self.bridge.check_trajectory(self.trace, 30.2)['valid'])
        self.feed(30.3, [(.2, 0., .3)])
        self.assertFalse(self.bridge.check_trajectory(self.trace, 30.3)['valid'])

    def test_local_hits_do_not_move_with_global_localization_corrections(self):
        self.feed(40., [(.5, 0., .4)])
        original = self.sink.grids['local_obstacles'][0]['cells']
        self.feed(40.2, offset=.6)
        local, frame, ns = self.sink.grids['local_obstacles']
        self.assertEqual('walker_map', frame)
        self.assertEqual(original, local['cells'])
        self.assertEqual(round(40.2e9), ns)
        self.assertAlmostEqual(.6, self.sink.poses[-1][1][0])
        self.assertEqual('walker_prior_map', self.sink.grids['static_map'][1])
        self.assertEqual('trajectory_start_mismatch', self.bridge.check_trajectory(self.trace, 40.2)['reason'])
        self.assertTrue(self.bridge.check_trajectory(self.trace, 40.2, 'walker_map')['valid'])
        through_hit = [[0., 0., 0.], [.5, 0., 0.]]
        self.assertEqual('collision', self.bridge.check_trajectory(through_hit, 40.2, 'walker_map')['reason'])

    def test_no_midair_return_or_unseen_gap_passes_for_ground_corridor(self):
        high = [(x, y, 5.) for x, y, _ in self.fan]
        self.feed(55., high, fan=False)
        self.assertFalse(self.bridge.check_trajectory(self.trace, 55.)['observation_supported'])
        gap = [(x, y, z) for x, y, z in self.fan if abs(y) > .30]
        self.feed(55.1, gap, fan=False)
        self.assertFalse(self.bridge.check_trajectory(self.trace, 55.1)['valid'])
        self.feed(55.2, [(0., 1., 0.)], fan=False)
        self.assertFalse(self.bridge.check_trajectory([[0., 0., 0.], [.01, 0., 0.]], 55.2)['valid'])

    @unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS 2 message types')
    def test_private_ros_transport_qos_stamps_and_signed_unknown_cells(self):
        from std_msgs.msg import Header
        from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
        messages = {}
        qos = {}
        class Publisher:
            def __init__(self, topic):
                self.topic = topic
            def publish(self, msg):
                messages[self.topic] = msg
        def publisher(_type, topic, profile):
            qos[topic] = profile
            return Publisher(topic)
        def header(frame, ns):
            h = Header()
            h.frame_id = frame
            h.stamp.sec, h.stamp.nanosec = divmod(ns, 10**9)
            return h
        node = SimpleNamespace(create_publisher=publisher, header=header)
        output = RosOutput(node, '/replay/nav2')
        ns = 12_345_678_901
        output.grid('static_map', self.node.grid, 'walker_prior_map', ns)
        output.pose([1., 2., .5], [0., 0., -.25], [-.1, .02, -.03], ns)
        grid = messages['/replay/nav2/static_map']
        self.assertEqual(list(grid.data[:2]), [-1, 100])
        self.assertEqual((grid.header.stamp.sec, grid.header.stamp.nanosec), (12, 345678901))
        for name in ('static_map', 'global_obstacles', 'local_obstacles', 'tf_static'):
            profile = qos['/replay/nav2/'+name]
            self.assertEqual(profile.reliability, ReliabilityPolicy.RELIABLE)
            self.assertEqual(profile.durability, DurabilityPolicy.TRANSIENT_LOCAL)
        transforms = messages['/replay/nav2/tf'].transforms
        self.assertEqual([(t.header.frame_id, t.child_frame_id) for t in transforms],
                         [('walker_prior_map', 'walker_map'), ('walker_map', 'walker_nav_base')])
        self.assertTrue(all(t.header.stamp == grid.header.stamp for t in transforms))
        odom = messages['/replay/nav2/odom']
        self.assertEqual(odom.header.stamp, grid.header.stamp)
        self.assertEqual(odom.twist.twist.linear.x, -.1)

    def test_known_self_occlusion_is_not_view_support(self):
        self.node.profile['geometry']['self_boxes'] = [
            dict(min=[.5, -.1, -.2], max=[.8, .1, .2], verified=True)]
        self.feed(60.)
        self.assertFalse(self.bridge.check_trajectory(self.trace, 60.)['observation_supported'])

    def test_unobserved_static_unknown_and_walls_remain_blocking(self):
        for i, value in enumerate((255, 100)):
            grid = self.node.grid
            cells = bytearray(grid['cells'])
            cells[40*80+45] = value
            self.node.grid = dict(grid, cells=bytes(cells))
            self.feed(62.+i)
            out = self.bridge.check_trajectory(self.trace, 62.+i)
            self.assertFalse(out['valid'])
            self.assertEqual('unknown' if value == 255 else 'collision', out['reason'])

    def test_global_clear_requires_complete_newer_verified_column(self):
        self.node.profile['observation']['rays_validated'] = True
        hits = [(.425, .025, .4)]
        for ts in (70., 70.1, 70.2):
            self.feed(ts, hits)
        def free_columns(volume, stamp, complete):
            # Fixture of the downstream voxel state generated by validated timed rays.
            g = volume.grid
            ix, iy, _ = g.cell(hits[0])
            states = np.frombuffer(g.states, np.int8).reshape(g.shape[::-1])
            times = np.frombuffer(g.times, np.float64).reshape(g.shape[::-1])
            stop = None if complete else -1
            states[:stop, iy, ix] = 0
            times[:stop, iy, ix] = stamp
            volume.mode = 'timed_rays'
        self.feed(70.3, before_bridge=lambda v: free_columns(v, 70.25, False))
        self.assertIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.feed(70.4, before_bridge=lambda v: free_columns(v, 70.1, True))
        self.assertIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.feed(70.5, before_bridge=lambda v: free_columns(v, 70.45, True))
        self.assertNotIn(100, self.sink.grids['global_obstacles'][0]['cells'])
        self.assertIn(100, self.sink.grids['local_obstacles'][0]['cells'])

    def test_rolling_window_preserves_physical_hit_on_recentering(self):
        cfg = self.node.profile
        before = rolling_grid(None, cfg, .05, [0., 0., 0.])
        before.update([(.42, .12, .4)], IDENTITY, IDENTITY, IDENTITY, 7.)
        after = rolling_grid(before, cfg, .05, [.21, -.13, 0.])
        row, col = np.argwhere(after.last_seen == 7.)[0]
        self.assertLess(abs(after.origin[0]+(col+.5)*.05-.42), .025)
        self.assertLess(abs(after.origin[1]+(row+.5)*.05-.12), .025)

    def test_signed_measured_twist_and_correction_composition(self):
        history = [dict(position=[-.12*t, .05*t, 0.], yaw=0., stamp=5.+t) for t in (0., .1, .2, .3)]
        np.testing.assert_allclose(measured_twist(history, 5.3), [-.12, .05, 0.], atol=1e-9)
        self.assertIsNone(measured_twist(history, 6.))
        base, prior = [1.2, -.7, 1.6], [-.2, 1.3, -1.7]
        np.testing.assert_allclose(to_prior(base, correction_for(base, prior)), prior)

    def board_fixture(self, timestamp):
        n = self.node
        n.profile = validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        n.volume = LiveVolume(n.profile)
        cells = np.zeros((160, 160), np.uint8)
        cells[[0, -1], :] = cells[:, [0, -1]] = 100
        n.grid = dict(width=160, height=160, resolution=.05, origin=[-4., -4., 0.], cells=cells.tobytes())
        n.direct_obstacles = DirectObstacleGrid(n.profile, n.grid)
        floor = n.profile['ground']['local_z']
        delta_z = n.profile['ground']['prior_z']-floor
        imu_to_base = n.profile['imu_to_base']
        imu_q = conjugate(imu_to_base['rotation'])
        shift = rotate(imu_q, imu_to_base['translation'])
        imu = dict(position=[-shift[0], -shift[1], floor-shift[2]], rotation=imu_q)
        n.base_pose = compose_pose(imu, imu_to_base)
        pose = dict(IDENTITY, position=[0., 0., delta_z])
        n.prior_pose = compose_pose(pose, dict(translation=n.base_pose['position'], rotation=n.base_pose['rotation']))
        points = np.array([[2.8*math.cos(a), 2.8*math.sin(a), floor+h]
                           for a in np.linspace(-1.52, 1.52, 301) for h in (0., .45, .95)], dtype=np.float32)
        n.consumed_ns = round(timestamp*1e9)
        n.transforms[n.consumed_ns] = pose
        n.pose_stamp = n.cloud_stamp = timestamp
        n.volume.update(points, n.base_pose, timestamp, n.consumed_ns)
        n.direct_obstacles.update(points, n.base_pose, pose, n.prior_pose, timestamp)
        self.bridge.observe_scan(points, imu, n.consumed_ns)
        self.bridge.update(timestamp)
        return imu, points

    def test_board_replay_calibration_and_cloud_drive_forward_and_turns(self):
        self.board_fixture(80.)
        for rate in (0., -.25, .15, .25):
            path = [[.25*math.sin(t*rate)/rate if rate else .25*t,
                     .25*(1.-math.cos(t*rate))/rate if rate else 0., t*rate]
                    for t in np.linspace(0., 3., 31).tolist()]
            result = self.bridge.check_trajectory(path, 80.1, 'walker_map')
            self.assertTrue(result['valid'], (rate, result))
            self.assertTrue(result['observation_supported'])
            self.assertFalse(result['coverage_sufficient'])

    def test_configured_turns_use_observed_front_and_leave_full_footprint_checks_enabled(self):
        cfg = validate_profile(json.loads((ROOT/'config/navigation.json').read_text()))['config']
        support = ReturnSupport(ROOT)
        # Use the measured inverted installation's +X forward convention.
        imu = dict(IDENTITY, rotation=[1., 0., 0., 0.])
        base = dict(IDENTITY, position=[0., 0., -1.54])
        angles = np.linspace(-math.pi/2, math.pi/2, 1800)
        floor = np.column_stack((4*np.cos(angles), 4*np.sin(angles), np.full(len(angles), -1.54)))
        support.observe(floor, imu, base, cfg)
        for rate in (-.25, .15, .25):
            path = [[.25*math.sin(t*rate)/rate, .25*(1.-math.cos(t*rate))/rate, t*rate]
                    for t in np.linspace(0., 3., 31).tolist()]
            self.assertTrue(support.supports(path, cfg, .05))
        support.observe(floor, dict(IDENTITY, rotation=[0., 0., 1., 0.]), base, cfg)
        self.assertFalse(support.supports(self.trace, cfg, .05))


if __name__ == '__main__':
    unittest.main()
