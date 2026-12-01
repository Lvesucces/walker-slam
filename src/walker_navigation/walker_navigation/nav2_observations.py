"""Observation-derived inputs for the private Nav2 graph.

A zero in a dynamic overlay means no active mark. Only the selected map supplies
known traversability. Angular support from returns is a separate, weaker claim
than verified free space throughout the height of the moving footprint.
"""
from array import array
import math

import numpy as np
import yaml

from .geometry import check_sweep, footprint, motion_valid, samples, wrap
from .live_observation import DirectObstacleGrid, rotation
from .observations import verified_boxes
from .pipeline import to_local, to_prior
from .state import INPUT_MAX_AGE
from .tracking import FIT_WINDOW


PRIOR = 'walker_prior_map'
ODOM = 'walker_map'
BASE = 'walker_nav_base'
IDENTITY = dict(position=[0., 0., 0.], rotation=[0., 0., 0., 1.], yaw=0.)
ANGLE_BINS = 90


def planar(pose):
    return [*pose['position'][:2], pose['yaw']]


def correction_for(base, prior):
    yaw = wrap(prior[2] - base[2])
    c, s = math.cos(yaw), math.sin(yaw)
    return [prior[0]-c*base[0]+s*base[1], prior[1]-s*base[0]-c*base[1], yaw]


def measured_twist(history, stamp):
    """Fit signed velocity in the latest measured body frame, including lateral motion."""
    poses = [p for p in history if 0 <= stamp-p['stamp'] <= FIT_WINDOW]
    if len(poses) < 3 or abs(poses[-1]['stamp']-stamp) > 1.e-6:
        return None
    times = np.array([p['stamp']-stamp for p in poses])
    gaps = np.diff(times)
    if times[-1]-times[0] < .15 or (gaps <= 0).any() or (gaps > .25).any():
        return None
    yaw = np.unwrap([p['yaw'] for p in poses])
    values = np.column_stack(([p['position'][0] for p in poses],
                              [p['position'][1] for p in poses], yaw))
    weights = times-times.mean()
    vx, vy, wz = weights @ (values-values[-1]) / (weights @ weights)
    c, s = math.cos(yaw[-1]), math.sin(yaw[-1])
    return [float(c*vx+s*vy), float(-s*vx+c*vy), float(wz)]


class RosOutput:
    def __init__(self, node, namespace):
        from geometry_msgs.msg import TransformStamped
        from nav_msgs.msg import OccupancyGrid, Odometry
        from tf2_msgs.msg import TFMessage
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        self.node = node
        self.types = OccupancyGrid, Odometry, TFMessage, TransformStamped
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        dynamic = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        prefix = '/' + namespace.strip('/') + '/'
        self.grids = {name: node.create_publisher(OccupancyGrid, prefix+name, latched)
                      for name in ('static_map', 'global_obstacles', 'local_obstacles')}
        self.odom = node.create_publisher(Odometry, prefix+'odom', dynamic)
        self.tf = node.create_publisher(TFMessage, prefix+'tf', dynamic)
        # Both live links are dynamic. Reserve the standard private static channel.
        self.tf_static = node.create_publisher(TFMessage, prefix+'tf_static', latched)

    def grid(self, name, grid, frame, ns):
        msg = self.types[0]()
        msg.header = self.node.header(frame, ns)
        msg.info.map_load_time = msg.header.stamp
        msg.info.width, msg.info.height = grid['width'], grid['height']
        msg.info.resolution = float(grid['resolution'])
        msg.info.origin.position.x, msg.info.origin.position.y = map(float, grid['origin'][:2])
        msg.info.origin.orientation.w = 1.
        msg.data = array('b', bytes(grid['cells']))
        self.grids[name].publish(msg)

    def pose(self, base, correction, twist, ns):
        transforms = []
        for parent, child, pose in ((PRIOR, ODOM, correction), (ODOM, BASE, base)):
            t = self.types[3]()
            t.header, t.child_frame_id = self.node.header(parent, ns), child
            t.transform.translation.x, t.transform.translation.y = map(float, pose[:2])
            t.transform.rotation.z = math.sin(pose[2]/2)
            t.transform.rotation.w = math.cos(pose[2]/2)
            transforms.append(t)
        self.tf.publish(self.types[2](transforms=transforms))
        if twist is None:
            return
        msg = self.types[1]()
        msg.header, msg.child_frame_id = transforms[1].header, BASE
        msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, base[:2])
        msg.pose.pose.orientation = transforms[1].transform.rotation
        msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z = twist
        self.odom.publish(msg)


class ReturnSupport:
    """A 2-D view-support diagnostic from actual finite, forward, height-bounded returns."""
    def __init__(self, root):
        config = yaml.safe_load((root/'config/fastlio.yaml').read_text())
        mapping = config['/**']['ros__parameters']['mapping']
        self.translation = np.asarray(mapping['extrinsic_T'], dtype=float)
        self.axes = np.asarray(mapping['extrinsic_R'], dtype=float).reshape(3, 3)
        self.minimum = float(yaml.safe_load((root/'config/lidar_filter.yaml').read_text())['min_range'])
        self.reach = np.zeros(ANGLE_BINS)
        self.origin = np.zeros(2)
        self.yaw = 0.

    def observe(self, points, imu, base, profile):
        self.reach.fill(0.)
        imu_axes = rotation(imu['rotation'])
        sensor_axes = imu_axes @ self.axes
        origin = imu['position'] + imu_axes @ self.translation
        self.origin = origin[:2]
        self.yaw = math.atan2(sensor_axes[1, 0], sensor_axes[0, 0])
        pts = np.asarray(points, dtype=float).reshape(-1, 3)
        offset = pts-origin
        valid = np.isfinite(pts).all(axis=1)
        valid &= (offset @ sensor_axes[:, 0] >= 0.) & (np.linalg.norm(offset, axis=1) >= self.minimum)
        floor = base['position'][2]
        tolerance = profile['ground']['tolerance']
        valid &= (pts[:, 2] >= floor-tolerance) & (pts[:, 2] <= floor+profile['geometry']['z_max']+tolerance)
        body_axes = rotation(base['rotation'])
        sensor_body = (origin-base['position']) @ body_axes
        direction = offset @ body_axes
        for box in verified_boxes(profile['geometry']['self_boxes']):
            # Ray/box slab intersection. A return on, inside or beyond a surveyed
            # self-occluding body cannot support the hidden corridor behind it.
            start = np.zeros(len(pts))
            end = np.ones(len(pts))
            for axis in range(3):
                d = direction[:, axis]
                lo = box['min'][axis]-sensor_body[axis]
                hi = box['max'][axis]-sensor_body[axis]
                parallel = abs(d) < 1.e-10
                a = np.divide(lo, d, out=np.zeros_like(d), where=~parallel)
                b = np.divide(hi, d, out=np.zeros_like(d), where=~parallel)
                start = np.maximum(start, np.where(parallel, -math.inf, np.minimum(a, b)))
                end = np.minimum(end, np.where(parallel, math.inf, np.maximum(a, b)))
                if lo > 0 or hi < 0:
                    end[parallel] = -math.inf
            valid &= start > end
        offset = offset[valid]
        bins, inside, distances = self.polar(offset[:, :2])
        # Returns establish sampled azimuth/range support, never 3-D free space.
        # A closer obstacle in the same sector limits support behind that obstacle.
        np.maximum.at(self.reach, bins[inside], distances[inside])
        above_floor = pts[valid, 2] >= floor+profile['ground'].get('obstacle_min_height', tolerance)
        cap = np.full(ANGLE_BINS, math.inf)
        targets = inside & above_floor
        np.minimum.at(cap, bins[targets], distances[targets])
        np.minimum(self.reach, cap, out=self.reach)

    def polar(self, offset):
        angle = (np.arctan2(offset[:, 1], offset[:, 0])-self.yaw+math.pi) % (2*math.pi)-math.pi
        valid = (angle >= -math.pi/2) & (angle <= math.pi/2)
        bins = np.clip(np.floor((angle+math.pi/2)*(ANGLE_BINS/math.pi)), 0, ANGLE_BINS-1).astype(int)
        return bins, valid, np.linalg.norm(offset, axis=1)

    def supports(self, path, profile, resolution):
        if not np.any(self.reach):
            return False
        vertices = np.asarray(footprint(profile, resolution/2))
        edges = np.roll(vertices, -1, axis=0)-vertices
        # Sample at most half a cell apart along both time and footprint edges.
        boundary = np.vstack([v + np.arange(n)[:, None]*e/n for v, e in zip(vertices, edges)
                              for n in [max(1, math.ceil(np.linalg.norm(e)/(resolution/2)))]])
        radius = np.linalg.norm(vertices, axis=1).max()
        poses = np.array(list(samples(path, radius, resolution/2)))
        c, s = np.cos(poses[:, 2:3]), np.sin(poses[:, 2:3])
        x = poses[:, 0:1]+c*boundary[:, 0]-s*boundary[:, 1]
        y = poses[:, 1:2]+s*boundary[:, 0]+c*boundary[:, 1]
        points = np.column_stack((x.ravel(), y.ravel()))
        # The physical envelope already occupied at the measured start is not newly swept.
        dx, dy = (points-poses[0, :2]).T
        bx, by = c[0, 0]*dx+s[0, 0]*dy, -s[0, 0]*dx+c[0, 0]*dy
        newly_swept = np.zeros(len(points), dtype=bool)
        for (u, v), (ex, ey) in zip(vertices, edges):
            # The observation support grid cannot distinguish sub-cell motion.
            # The complete footprint, including this strip, was collision-checked.
            newly_swept |= ex*(by-v)-ey*(bx-u) < -resolution/2*math.hypot(ex, ey)-1.e-9
        # A short start or a stationary prediction still needs returns across
        # the front of the candidate. An arbitrary isolated return is insufficient.
        leading = boundary[:, 0] >= .5*vertices[:, 0].max()
        newly_swept[-len(boundary):] |= leading
        offset = points[newly_swept]-self.origin
        bins, inside, distances = self.polar(offset)
        if not inside.all():
            return False
        # Each boundary sample represents a finite edge interval. Check the
        # intersecting azimuth bins too so a hole between samples cannot pass.
        spread = np.ceil(np.arctan2(resolution/4, distances)*(ANGLE_BINS/math.pi)).astype(int)
        covered = self.reach[bins] >= distances
        for delta in range(1, min(ANGLE_BINS-1, int(spread.max()))+1):
            hit = (self.reach[np.maximum(bins-delta, 0)] >= distances)
            hit &= self.reach[np.minimum(bins+delta, ANGLE_BINS-1)] >= distances
            covered &= (spread < delta) | hit
        return bool(covered.all())


def rolling_grid(previous, profile, resolution, base):
    n = int(math.ceil(profile['observation']['window_m']/resolution))
    origin = [(math.floor(x/resolution)-n//2)*resolution for x in base[:2]]
    if previous is not None and np.allclose(previous.origin, origin, atol=1.e-9, rtol=0.):
        return previous
    result = DirectObstacleGrid(profile, dict(width=n, height=n, resolution=resolution, origin=origin))
    if previous is None:
        return result
    dx, dy = (round((o-p)/resolution) for o, p in zip(origin, previous.origin))
    if abs(dx) < n and abs(dy) < n:
        result.last_seen[max(0,-dy):min(n,n-dy), max(0,-dx):min(n,n-dx)] = (
            previous.last_seen[max(0,dy):min(n,n+dy), max(0,dx):min(n,n+dx)])
    return result


class Nav2Observations:
    def __init__(self, node, namespace, *, output=None, confirmation_scans=None,
                 max_hit_gap=None, global_memory_s=None):
        self.node = node
        self.output = output if output is not None else RosOutput(node, namespace)
        def parameter(name, provided, default):
            return node.declare_parameter(name, default).value if provided is None else provided
        self.hit_threshold = parameter('global_obstacle_confirmation_scans', confirmation_scans, 3)
        self.max_hit_gap = parameter('global_obstacle_max_hit_gap_s', max_hit_gap, .35)
        self.memory_s = parameter('global_obstacle_memory_s', global_memory_s, 15.)
        if (type(self.hit_threshold) is not int or not 1 <= self.hit_threshold <= 255 or
                not 0 < self.max_hit_gap <= INPUT_MAX_AGE or not 0 < self.memory_s <= 3600.):
            raise ValueError('Invalid global obstacle confirmation or memory parameters')
        self.view = ReturnSupport(node.root)
        self.reset()

    def identity(self):
        session = self.node.session
        return (id(self.node.grid), *(session.get(k) for k in (
            'base_map_id', 'base_fingerprint', 'nav_revision', 'profile_hash',
            'nav_session_id', 'session_id', 'generation')))

    def reset(self):
        self.identity_key = self.identity()
        self.static_sent = False
        self.scan_ns = self.published_ns = None
        self.base = self.correction = self.local = self.local_map = self.combined = None
        shape = (self.node.grid['height'], self.node.grid['width'])
        self.counts = np.zeros(shape, np.uint8)
        self.confirmed = np.full(shape, -math.inf)
        self.view.reach.fill(0.)

    def fresh(self, now):
        n = self.node
        if (self.scan_ns is None or self.identity_key != self.identity() or
                n.geometry_error or n.consumed_ns != self.scan_ns or self.scan_ns not in n.transforms):
            return False
        stamp = self.scan_ns/1e9
        return (n.pose_stamp == stamp and n.cloud_stamp == stamp and
                0 <= now-stamp < INPUT_MAX_AGE and n.localization_valid())

    def observe_scan(self, points, imu_pose, ns):
        n = self.node
        if self.identity_key != self.identity() or (self.scan_ns is not None and ns < self.scan_ns):
            self.reset()
        if self.scan_ns == ns:
            return
        if (ns not in n.transforms or ns != n.consumed_ns or n.geometry_error or
                n.base_pose is None or n.prior_pose is None or n.direct_obstacles is None or
                not n.localization_valid()):
            self.counts.fill(0)
            return
        stamp = ns/1e9
        if n.pose_stamp != stamp or n.cloud_stamp != stamp:
            return
        self.base = planar(n.base_pose)
        self.correction = correction_for(self.base, planar(n.prior_pose))
        self.view.observe(points, imu_pose, n.base_pose, n.profile)
        self.local = rolling_grid(self.local, n.profile, n.grid['resolution'], self.base)
        self.local.update(points, n.base_pose, IDENTITY, n.base_pose, stamp, height_transform=(n.transforms.get(ns) or getattr(n, 'last_transform', None)))
        if self.scan_ns is None or (ns-self.scan_ns)/1e9 > self.max_hit_gap:
            self.counts.fill(0)
        hits = n.direct_obstacles.last_seen == stamp
        self.counts[~hits] = 0
        self.counts[hits] = np.minimum(self.counts[hits].astype(np.uint16)+1, self.hit_threshold)
        self.confirmed[self.counts >= self.hit_threshold] = stamp
        self.confirmed[self.confirmed < stamp-self.memory_s] = -math.inf
        self.clear_with_rays(stamp)
        self.scan_ns = ns

    def clear_with_rays(self, stamp):
        volume = self.node.volume
        if (not self.node.profile['observation']['rays_validated'] or volume is None or
                volume.mode != 'timed_rays' or volume.grid is None):
            return
        iy, ix = np.where(np.isfinite(self.confirmed))
        if not len(ix):
            return
        g = volume.grid
        shape = g.shape[::-1]
        states = np.frombuffer(g.states, np.int8).reshape(shape)
        times = np.frombuffer(g.times, np.float64).reshape(shape)
        free = (states == 0) & (times <= stamp) & (times >= stamp-g.ttl)
        columns = np.where(free, times, -math.inf).min(axis=0)
        # Require every local voxel column overlapping the prior cell (including
        # its rotated corners) to have newer validated free evidence at all heights.
        source = self.node.grid
        r = source['resolution']
        x, y = source['origin'][0]+ix*r, source['origin'][1]+iy*r
        tx, ty, yaw = self.correction
        c, s = math.cos(yaw), math.sin(yaw)
        x0, y0 = c*(x-tx)+s*(y-ty), -s*(x-tx)+c*(y-ty)
        def bounds(start, offsets, origin):
            lo = np.floor((start+min(offsets)-origin)/g.resolution+1.e-9).astype(int)
            hi = np.ceil((start+max(offsets)-origin)/g.resolution-1.e-9).astype(int)-1
            return lo, hi
        left, right = bounds(x0, [0., c*r, s*r, (c+s)*r], g.origin[0])
        lower, upper = bounds(y0, [0., -s*r, c*r, (c-s)*r], g.origin[1])
        cleared = (left >= 0) & (right < g.shape[0]) & (lower >= 0) & (upper < g.shape[1])
        for dy in range(int((upper-lower).max())+1):
            for dx in range(int((right-left).max())+1):
                u, v = left+dx, lower+dy
                overlap = (u <= right) & (v <= upper)
                when = columns[np.clip(v, 0, g.shape[1]-1), np.clip(u, 0, g.shape[0]-1)]
                cleared &= ~overlap | (when > self.confirmed[iy, ix])
        self.confirmed[iy[cleared], ix[cleared]] = -math.inf

    def update(self, now):
        if self.identity_key != self.identity():
            self.reset()
        n = self.node
        if not self.static_sent:
            self.output.grid('static_map', n.grid, PRIOR, self.scan_ns or 0)
            self.static_sent = True
        if self.scan_ns == self.published_ns or not self.fresh(now):
            return
        ns = self.scan_ns
        stamp = ns/1e9
        marks = np.isfinite(self.confirmed)
        overlay = dict(n.grid, cells=(marks.astype(np.uint8)*100).tobytes())
        base = np.frombuffer(n.grid['cells'], dtype=np.uint8).reshape(marks.shape)
        self.combined = dict(n.grid, cells=np.where(marks, 100, base).astype(np.uint8).tobytes())
        self.local_map = dict(width=self.local.width, height=self.local.height, resolution=self.local.resolution,
                              origin=[*self.local.origin, 0.], cells=self.local.slice_local(
                                  self.local.origin, self.local.width, stamp, INPUT_MAX_AGE))
        self.output.grid('global_obstacles', overlay, PRIOR, ns)
        self.output.grid('local_obstacles', self.local_map, ODOM, ns)
        self.output.pose(self.base, self.correction, measured_twist(n.base_history, stamp), ns)
        self.published_ns = ns

    def check_near_path(self, path, now, lookahead_m=2.0, probe_spacing=0.35):
        """Immediate 1-frame live-obstacle check along the next ~2 m of the active blue path."""
        if (not path or self.local_map is None or self.correction is None
                or self.base is None or not self.fresh(now)):
            return dict(valid=True, reason='no_near_path', probe_poses=[])
        limit = min(float(lookahead_m), max(0.5, self.local_map['width'] * self.local_map['resolution'] / 2.0 - 0.5))
        cur = to_prior(self.base, self.correction)
        idx = min(range(len(path)), key=lambda i: math.hypot(path[i][0] - cur[0], path[i][1] - cur[1]))
        near_prior = [path[idx]]
        acc = 0.0
        for i in range(idx + 1, len(path)):
            a, b = path[i - 1], path[i]
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            if acc + seg >= limit:
                if seg > 1e-6:
                    t = (limit - acc) / seg
                    near_prior.append([
                        a[0] + t * (b[0] - a[0]),
                        a[1] + t * (b[1] - a[1]),
                        wrap(a[2] + t * wrap(b[2] - a[2])),
                    ])
                break
            near_prior.append(b)
            acc += seg
        # Subsample circular probe centers every ~probe_spacing along the 2 m arc for 2D display
        probes = []
        next_d = probe_spacing
        d_acc = 0.0
        for i in range(1, len(near_prior)):
            a, b = near_prior[i - 1], near_prior[i]
            seg = math.hypot(b[0] - a[0], b[1] - a[1])
            while seg > 1e-6 and d_acc + seg >= next_d:
                t = (next_d - d_acc) / seg
                probes.append([
                    a[0] + t * (b[0] - a[0]),
                    a[1] + t * (b[1] - a[1]),
                    wrap(a[2] + t * wrap(b[2] - a[2])),
                ])
                next_d += probe_spacing
            d_acc += seg
        if len(near_prior) >= 2 and (not probes or math.hypot(near_prior[-1][0] - probes[-1][0], near_prior[-1][1] - probes[-1][1]) > 0.15):
            probes.append(near_prior[-1])
        near_local = [to_local(p, self.correction) for p in near_prior]
        checked = check_sweep(near_local, self.local_map, self.node.profile)
        if not checked['valid']:
            return dict(valid=False, reason='前方 2 m 路线出现突发障碍，零速等待重规划', probe_poses=probes)
        return dict(valid=True, reason='near_path_clear', probe_poses=probes)

    def coverage_sufficient(self, trajectory, now, frame=PRIOR):
        return self.check_trajectory(trajectory, now, frame)['coverage_sufficient']

    def check_trajectory(self, trajectory, now, frame=PRIOR):
        out = dict(valid=False, reason='stale_observation', coverage_sufficient=False,
                   observation_supported=False, input_stamp=self.scan_ns/1e9 if self.scan_ns is not None else None)
        if self.scan_ns != self.published_ns or not self.fresh(now):
            return out
        if frame not in (PRIOR, ODOM):
            return dict(out, reason='unknown_frame')
        try:
            if not 1 <= len(trajectory) <= 256:
                return dict(out, reason='invalid_trajectory')
            points = np.asarray(trajectory, dtype=float)
            if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
                return dict(out, reason='invalid_trajectory')
            local = points.tolist()
            if frame == PRIOR:
                local = [to_local(p, self.correction) for p in local]
            # MPPI may return its first predicted step. Include the measured start.
            resolution = self.node.grid['resolution']
            # Allow normal forward/turning displacement during 0.2-0.4 s sensor/controller
            # pipeline latency (0.25 m/s * 0.4 s = 0.10 m). self.base is still prepended
            # below for the full collision sweep so no safety margin is relaxed.
            if (math.dist(self.base[:2], local[0][:2]) > max(resolution, 0.18) or
                    abs(wrap(self.base[2]-local[0][2])) > 0.25):
                return dict(out, reason='trajectory_start_mismatch')
            motion = self.node.profile['motion']
            # The native controller's 30 × 0.1 s horizon also bounds the
            # validation workload before constructing any dense sweep arrays.
            distance = sum(math.dist(a[:2], b[:2]) for a, b in zip(local, local[1:]))
            if distance > 3.*motion['max_speed']+resolution or not motion_valid(local, self.node.profile):
                return dict(out, reason='trajectory_motion_model')
            local = [self.base, *local]
            prior = [to_prior(p, self.correction) for p in local]
            for path, grid in ((prior, self.combined), (local, self.local_map)):
                checked = check_sweep(path, grid, self.node.profile)
                if not checked['valid']:
                    return dict(out, reason=checked['reason'])
            volume = self.node.volume
            if (self.node.profile['observation']['rays_validated'] and volume is not None and
                    volume.grid is not None and volume.mode == 'timed_rays'):
                _, free = volume.projected(now, self.node.base_pose)
                g = volume.grid
                strict = dict(width=g.shape[0], height=g.shape[1], resolution=g.resolution, origin=g.origin,
                              cells=np.where(np.frombuffer(free, np.uint8), 0, 255).astype(np.uint8).tobytes())
                out['coverage_sufficient'] = check_sweep(local, strict, self.node.profile)['valid']
            out['observation_supported'] = self.view.supports(local, self.node.profile, resolution)
        except (TypeError, ValueError, OverflowError):
            return dict(out, reason='invalid_trajectory')
        out['valid'] = out['observation_supported'] or out['coverage_sufficient']
        out['reason'] = 'observed_trajectory' if out['valid'] else 'insufficient_forward_observations'
        return out
