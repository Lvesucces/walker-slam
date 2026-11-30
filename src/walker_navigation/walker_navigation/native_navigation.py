"""Bridge the existing Walker navigation session to the project-private Nav2 actions."""
from collections import deque
import json
import math
import time
import uuid

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.action import ActionClient
from std_msgs.msg import String

from .native_session import ActionSlot, ActionTimeout, CycleGate, ExecutionLease
from .native_stack import NativeStack
from .nav2_observations import Nav2Observations
from .node import Navigation, planar, stamp
from .pipeline import to_prior
from .replanning import arrived
from .state import CONTROL_TTL, INPUT_MAX_AGE, LOCAL_COMPUTE_BUDGET

NAMESPACE = '/walker_slam/navigation/native'


def path_poses(message):
    poses = []
    for item in message.poses:
        p, q = item.pose.position, item.pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        if not all(map(math.isfinite, (p.x, p.y, yaw))):
            return []
        poses.append([p.x, p.y, yaw])
    return poses


class NativeNavigation(Navigation):
    backend = 'nav2'

    def __init__(self, args):
        super().__init__(args)
        self.instance = str(uuid.uuid4())
        self.nav2_observations = None if self.state.profile['missing'] else Nav2Observations(self, NAMESPACE)
        self.execution_lease = ExecutionLease(self.runtime)
        self.gate = CycleGate(self.instance, self.profile['motion'])
        self.actions = ActionSlot()
        self.wanted = None
        self.completed = False
        self.retry_at = 0.
        self.last_stack_restart = -math.inf
        self.execution_id = None
        self.grid_transforms = deque(maxlen=24)
        self.last_cycle = None
        self.checked = None
        self.lifecycle_clients = {name: self.create_client(GetState, NAMESPACE+'/'+name+'/get_state')
                                  for name in ('planner_server', 'controller_server', 'bt_navigator')}
        self.lifecycle_requests = {}
        self.active_servers = set()
        self.next_lifecycle_check = 0.
        self.plan_client = ActionClient(self, ComputePathToPose, NAMESPACE + '/compute_path_to_pose')
        self.nav_client = ActionClient(self, NavigateToPose, NAMESPACE + '/navigate_to_pose')
        costmap_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, NAMESPACE + '/global_costmap/costmap',
                                 lambda grid: self.pubs['global_costmap'].publish(grid), costmap_qos)
        self.create_subscription(OccupancyGrid, NAMESPACE + '/local_costmap/costmap',
                                 self.on_local_costmap, costmap_qos)
        self.create_subscription(Path, NAMESPACE + '/plan', self.on_path, 10)
        self.create_subscription(String, NAMESPACE + '/control_cycle', self.on_cycle, 5)
        self.stack = NativeStack(self.root, NAMESPACE, self.instance)
        if self.nav2_observations is not None:
            self.stack.start()

    def on_local_costmap(self, grid):
        obs = self.nav2_observations
        if obs is None or obs.correction is None or grid.header.frame_id != 'walker_map' or not obs.fresh(self.now()):
            return
        ns = stamp(grid)
        age = self.now() - ns/1e9
        if not 0 <= age < INPUT_MAX_AGE:
            return
        pose_at_stamp = next((transform for t, transform in reversed(self.grid_transforms)
                              if 0 <= ns - t <= 250_000_000), None)
        if pose_at_stamp is None:
            return
        origin = grid.info.origin
        yaw = math.atan2(2*(origin.orientation.w*origin.orientation.z + origin.orientation.x*origin.orientation.y),
                         1-2*(origin.orientation.y**2 + origin.orientation.z**2))
        x, y, yaw = to_prior([origin.position.x, origin.position.y, yaw], pose_at_stamp)
        origin.position.x, origin.position.y = x, y
        origin.orientation.z, origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        grid.header.frame_id = 'walker_prior_map'
        self.pubs['local_costmap'].publish(grid)
        if self.volume.grid and self.pubs['coverage'].get_subscription_count():
            voxels = self.volume.grid
            if self.profile['observation']['rays_validated']:
                _, covered = self.volume.projected(self.now(), self.base_pose)
                cells = bytes(0 if observed else 255 for observed in covered)
            else:
                cells = bytes([255]) * (voxels.shape[0] * voxels.shape[1])
            coverage = dict(width=voxels.shape[0], height=voxels.shape[1], cells=cells,
                            origin=voxels.origin, resolution=voxels.resolution)
            self.publish_grid('coverage', coverage, 'walker_prior_map', obs.scan_ns, obs.correction)

    def servers_active(self):
        for name, request in list(self.lifecycle_requests.items()):
            if request.done():
                del self.lifecycle_requests[name]
                if request.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    self.active_servers.add(name)
        if len(self.active_servers) == len(self.lifecycle_clients):
            return True
        now = time.monotonic()
        if now >= self.next_lifecycle_check:
            for name, client in self.lifecycle_clients.items():
                if name not in self.active_servers and name not in self.lifecycle_requests and client.service_is_ready():
                    self.lifecycle_requests[name] = client.call_async(GetState.Request())
            self.next_lifecycle_check = now + .25
        return False

    def annotate_sample(self, sample):
        sample.update(backend=self.backend, execution_id=self.execution_id)
        if self.execution_id is None and sample['valid']:
            sample.update(preview_candidate=True, valid=False, candidate_control=sample.pop('control'))

    def withdraw(self, reason, state='preview_stale'):
        self.last_cycle = self.control_proposal = self.checked = None
        self.state.local_valid_until = self.state.local_result_at = None
        self.state.reason = reason
        self.state.result.update(state=state, reason=reason, path_valid=bool(self.path),
                                 local_trajectory_valid=False, coverage_sufficient=False)
        if self.local_candidate:
            self.local_candidate = []
            self.publish_path('local_trajectory', [])

    def change_task(self, key):
        self.actions.revoke()
        self.wanted = key
        self.completed = False
        self.retry_at = 0.
        self.execution_id = None
        self.state.invalidate('导航任务已切换')
        self.clear()
        self.gate.reset(self.get_clock().now().nanoseconds)
        self.withdraw('等待 Nav2 任务就绪', 'planning' if key else 'paused_stale')

    def active(self):
        return (self.wanted is not None and self.actions.key == self.wanted
                and not self.actions.revoked and not self.stop_requested)

    def on_path(self, message):
        if not self.active() or not self.goal or message.header.frame_id != 'walker_prior_map':
            return
        ns = stamp(message)
        if not self.gate.start_ns <= ns <= self.get_clock().now().nanoseconds:
            return
        poses = path_poses(message)
        if not poses:
            return
        goal = self.goal
        if math.hypot(poses[-1][0]-goal['x'], poses[-1][1]-goal['y']) > self.profile['motion']['goal_position_tolerance'] + self.grid['resolution']:
            return
        self.path, self.path_stamp = poses, str(ns)
        self.gate.record_path(ns)
        self.state.result['path_valid'] = True
        self.publish_path('path', poses, ns)

    def on_cycle(self, message):
        if not self.active() or self.wanted[1] == 'plan':
            return
        try:
            cycle = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(cycle, dict) or cycle.get('instance_id') != self.instance:
            return
        if type(cycle.get('sequence')) is not int or cycle['sequence'] <= self.gate.sequence:
            return
        now = self.now()
        if not self.gate.accept(cycle, now):
            self.withdraw('局部暂时没有可行速度，停车等待下一轮' if cycle.get('state') == 'waiting' else '等待当前路线的新鲜局部控制')
            return
        self.last_cycle = cycle
        self.apply_cycle(now)

    def apply_cycle(self, now):
        cycle = self.last_cycle
        if cycle is None:
            return
        sent = cycle['stamp_ns'] / 1e9
        observed = cycle['input_stamp_ns'] / 1e9
        if now-sent > LOCAL_COMPUTE_BUDGET or now-observed >= INPUT_MAX_AGE:
            self.withdraw('局部控制已过期，等待新一轮规划')
            return
        sample_key = (cycle['sequence'], self.nav2_observations.published_ns)
        if self.checked == sample_key:
            return
        check = self.nav2_observations.check_trajectory(cycle['trajectory'], now, frame='walker_map')
        if not check['valid']:
            self.withdraw(check['reason'])
            return
        if self.velocity is None or not self.motion_compatible:
            self.withdraw(self.velocity_reason or '等待当前速度与前进模型相符')
            return
        if self.nav2_observations.correction is None:
            self.withdraw('等待地图与里程计的标定变换')
            return
        observed = min(observed, check['input_stamp'])
        if not 0 <= now-observed < INPUT_MAX_AGE:
            self.withdraw('等待当前传感器数据')
            return
        self.checked = sample_key
        poses = [to_prior(p, self.nav2_observations.correction) for p in cycle['trajectory']]
        sample_id = f"{self.instance}:{cycle['sequence']}"
        first = self.control_proposal is None or self.control_proposal['id'] != sample_id
        self.local_candidate = poses
        self.local_transform = list(self.transform)
        self.local_stamp = str(cycle['stamp_ns'])
        self.state.local_result_at = sent
        self.state.local_valid_until = min(sent+CONTROL_TTL, observed+INPUT_MAX_AGE)
        self.state.reason = ('Nav2 正在跟踪当前路线' if cycle['control'][0] > 1e-4
                             else '局部控制为零，等待下一轮观测')
        self.state.result.update(state='preview_ready', path_valid=bool(self.path), local_trajectory_valid=True,
                                 coverage_sufficient=check['coverage_sufficient'], reason=self.state.reason)
        self.control_proposal = dict(id=sample_id, at=sent, input_stamp=observed,
                                     epoch=self.state.epoch, control=cycle['control'])
        if first:
            self.publish_path('local_trajectory', poses, cycle['stamp_ns'])

    def restart_stack(self, reason, *, failed_current):
        # Dropping the action handle would leave the previous controller alive.
        self.execution_id = None
        self.withdraw(reason, 'no_route' if failed_current else 'planning')
        self.state.epoch += 1
        self.publish_control_sample()
        self.stack.close()
        self.actions = ActionSlot()
        self.instance = str(uuid.uuid4())
        self.gate = CycleGate(self.instance, self.profile['motion'])
        self.lifecycle_requests.clear()
        self.active_servers.clear()
        self.next_lifecycle_check = 0.
        self.clear()
        self.completed = failed_current
        now = time.monotonic()
        if now - self.last_stack_restart < 15.:
            self.stop_requested = True
            return
        self.last_stack_restart = now
        self.stack = NativeStack(self.root, NAMESPACE, self.instance)
        self.stack.start()

    def poll_actions(self):
        # Consume the result's path while its goal is still identifiable, even when
        # the plan topic is delivered after the action response.
        try:
            event = self.actions.poll()
        except ActionTimeout as exc:
            self.restart_stack(str(exc), failed_current=self.actions.key == self.wanted and not self.actions.revoked)
            return
        if event is None:
            return
        key, revoked, response = event
        if revoked or key != self.wanted:
            return
        success = response is not None and response.status == GoalStatus.STATUS_SUCCEEDED
        if success and key[1] == 'plan':
            msg = response.result.path
            poses = path_poses(msg)
            if poses and msg.header.frame_id == 'walker_prior_map':
                self.path, self.path_stamp = poses, str(stamp(msg))
                self.publish_path('path', poses, self.path_stamp)
                self.withdraw('全局路线已就绪', 'path_ready')
                self.completed = True
                return
        if success and self.prior_pose and arrived(planar(self.prior_pose), [self.goal[k] for k in ('x','y','yaw')], self.profile['motion']):
            self.withdraw('实测位置和朝向均已到达目标', 'goal_reached')
            self.completed = True
        elif key[1] == 'preview' and key[2] is None:
            self.withdraw('等待下一次局部预览')
            self.retry_at = time.monotonic() + 1.
        else:
            self.withdraw('Nav2 已结束任务，未找到可执行路线', 'no_route')
            self.completed = True

    def update(self):
        if self.nav2_observations is None:
            self.sync_session()
            return
        try:
            self.advance()
        except Exception:
            self.change_task(None)
            self.poll_actions()
            raise

    def advance(self):
        self.sync_session()
        try:
            self.stack.check()
        except RuntimeError as exc:
            self.restart_stack(str(exc), failed_current=self.wanted is not None)
            return
        self.consume_pair()
        now = self.now()
        self.state.observe(now, self.pose_stamp, self.cloud_stamp, self.localization_valid())
        self.nav2_observations.update(now)
        obs = self.nav2_observations
        if obs.published_ns is not None and obs.correction is not None:
            if self.grid_transforms and obs.published_ns < self.grid_transforms[-1][0]:
                self.grid_transforms.clear()
            if not self.grid_transforms or self.grid_transforms[-1][0] != obs.published_ns:
                self.grid_transforms.append((obs.published_ns, tuple(obs.correction)))
        mode = self.session['desired']
        ready = (not self.stop_requested and not self.geometry_error and not self.state.profile['missing']
                 and self.nav2_observations.fresh(now))
        trial = self.execution_lease.current(self.session, time.time()) if mode == 'preview' else None
        key = (self.last_command, mode, trial) if ready and self.goal and mode in ('plan','preview') else None
        if key != self.wanted:
            self.change_task(key)
        self.poll_actions()
        if key is None or self.completed:
            return
        if self.actions.key is not None:
            if self.active():
                self.apply_cycle(now)
            return
        if time.monotonic() < self.retry_at:
            return
        point = PoseStamped()
        point.header = self.header('walker_prior_map')
        point.pose.position.x, point.pose.position.y = float(self.goal['x']), float(self.goal['y'])
        yaw = self.goal['yaw']
        point.pose.orientation.z, point.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        plan = mode == 'plan'
        client = self.plan_client if plan else self.nav_client
        if not self.servers_active() or not client.server_is_ready():
            self.withdraw('等待 Nav2 生命周期节点激活', 'planning')
            return
        self.gate.reset(self.get_clock().now().nanoseconds)
        goal = ComputePathToPose.Goal() if plan else NavigateToPose.Goal()
        if plan:
            goal.goal, goal.planner_id = point, 'GridBased'
        else:
            goal.pose = point
        self.actions.start(key, client, goal)
        self.execution_id = trial
        self.withdraw('Nav2 正在规划', 'planning')

    def close(self):
        # Revoke the on-disk authorization before waiting for lifecycle shutdown.
        self.closing = self.stop_requested = True
        self.execution_id = None
        try:
            self.control_proposal = self.last_cycle = None
            self.state.invalidate('导航会话已结束')
            self.publish_control_sample()
            self.actions.revoke()
            self.actions.poll()
        finally:
            try:
                self.stack.close()
            finally:
                self.execution_id = None
                super().close()
