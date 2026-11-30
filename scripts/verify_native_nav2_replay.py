#!/usr/bin/env python3
"""Exercise real Nav2 actions on domain 87 using only generated maps, TF and wheel odometry."""
import argparse
from array import array
from collections import deque
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import statistics
import time
import tempfile
import xml.etree.ElementTree as ET
import uuid

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

from walker_navigation.geometry import footprint
from walker_navigation.native_stack import NativeStack

WORKSPACE = Path("/mnt/walker-slam/.runtime/native-nav2-dev")
NS = "/walker_slam/navigation/replay"
PRIOR, ODOM, BASE = "walker_prior_map", "walker_map", "walker_nav_base"
SCENARIOS = ("plan", "already_at_goal", "arrival", "oriented_goal", "crossing", "reroute", "slow_planner", "standstill", "speed_limit", "stale", "cancel", "blocked")
RELIABLE_MAP = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          reliability=ReliabilityPolicy.RELIABLE)


def stamp_ns(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def generated_grid(frame, rectangles=()):
    resolution, xmin, ymin, width, height = .1, -10., -9., 250, 180
    result = OccupancyGrid()
    result.header.frame_id = frame
    result.info.resolution = resolution
    result.info.width, result.info.height = width, height
    result.info.origin.position.x, result.info.origin.position.y = xmin, ymin
    result.info.origin.orientation.w = 1.
    cells = np.zeros((height, width), dtype=np.int8)
    for x0, x1, y0, y1 in rectangles:
        cells[max(0, math.floor((y0-ymin)/resolution)):min(height, math.ceil((y1-ymin)/resolution)),
              max(0, math.floor((x0-xmin)/resolution)):min(width, math.ceil((x1-xmin)/resolution))] = 100
    result.data = array("b", cells.tobytes())
    return result


def transform(parent, child, pose, stamp):
    t = TransformStamped()
    t.header.frame_id, t.header.stamp, t.child_frame_id = parent, stamp, child
    x, y, yaw = pose
    t.transform.translation.x, t.transform.translation.y = x, y
    t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
    return t


def timings(cycles):
    if len(cycles) < 2:
        return {"count": len(cycles)}
    gaps = np.diff([row[0] for row in cycles])
    delays = [c["replay_receipt_latency_s"] for _,c in cycles]
    return dict(count=len(cycles), median_interval_s=float(statistics.median(gaps)),
                p95_solve_start_to_receipt_s=float(np.percentile(delays,95)),
                p95_interval_s=float(np.percentile(gaps, 95)), longest_interval_s=float(max(gaps)))


class Replay(Node):
    def __init__(self, stack, profile, late_static_map=False):
        super().__init__("walker_direct_stack_replay", namespace=NS)
        self.stack = stack
        self.late_static_map = late_static_map
        self.allow_static_map = not late_static_map
        self.planner_active_ns = self.first_static_ns = None
        self.motion = profile["motion"]
        self.nose = max(p[0] for p in footprint(profile))
        self.cache = {}
        for name, kind, qos in (("static_map", OccupancyGrid, RELIABLE_MAP),
                                ("global_obstacles", OccupancyGrid, RELIABLE_MAP),
                                ("local_obstacles", OccupancyGrid, RELIABLE_MAP),
                                ("tf_static", TFMessage, RELIABLE_MAP), ("tf", TFMessage, 20),
                                ("odom", Odometry, 10)):
            self.cache[name] = self.create_publisher(kind, name, qos)
        self.limit_pub = self.create_publisher(SpeedLimit, "speed_limit", 10)
        self.paths, self.cycles, self.twists = [], [], []
        self.poses_sent = deque(maxlen=1000)
        self.plan_starts = {}
        self.costmap_service = self.create_client(GetCostmap, "global_costmap/get_costmap")
        self.create_subscription(GoalStatusArray, "compute_path_to_pose/_action/status", self.on_planner_status,
                                 RELIABLE_MAP)
        self.create_subscription(RosPath, "plan", self.on_plan, 20)
        self.create_subscription(String, "control_cycle", self.on_cycle, 50)
        self.create_subscription(Twist, "controller_twist", self.on_twist, 50)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.planner = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.active_state = self.create_client(GetState, "bt_navigator/get_state")
        self.static = generated_grid(PRIOR, [(-4.,-3.8,-1.8,6.), (9.5,9.7,-1.8,6.),
            (-4.,9.7,-1.8,-1.6), (-4.,9.7,5.8,6.), (1.6,4.7,1.55,2.1)])
        self.delay_next = False
        self.delay_hold = None
        self.delayed_at = self.released_at = 0.
        self.tree_temp = tempfile.TemporaryDirectory(dir=stack.root/".runtime", prefix="replay-tree-")
        native_tree = Path(get_package_share_directory("walker_navigation"))/"behavior_trees/navigate.xml"
        tree = ET.parse(native_tree)
        tree.find(".//ComputePathToPose").set("server_name", NS+"/relay_plan")
        self.relay_tree = Path(self.tree_temp.name)/"delay.xml"
        tree.write(self.relay_tree, encoding="utf-8")
        self.plan_relay = ActionServer(self, ComputePathToPose, "relay_plan", self.forward_plan,
            cancel_callback=lambda request: CancelResponse.ACCEPT, callback_group=ReentrantCallbackGroup())
        self.create_timer(.04, self.tick)
        self.nav_handle = self.result = None
        self.reset()

    def reset(self):
        self.fixed_odom = False
        self.pose = [-1.2, 0., 0.]
        self.speed = (0., 0.)
        self.last_velocity = self.last_tick = time.monotonic()
        self.next_grid = self.next_static = 0.
        self.local_on = True
        self.set_obstacles([], [])

    def set_obstacles(self, local, global_):
        self.local = generated_grid(ODOM, local)
        self.global_ = generated_grid(PRIOR, global_)
        self.next_grid = 0.

    async def forward_plan(self, outer):
        handle = await self.planner.send_goal_async(outer.request)
        if not handle.accepted:
            outer.abort()
            return ComputePathToPose.Result()
        reply = await handle.get_result_async()
        if self.delay_next and reply.status == GoalStatus.STATUS_SUCCEEDED:
            self.delay_next = False
            self.delay_hold = Future()
            self.delayed_at = time.monotonic()
            await self.delay_hold
            self.released_at = time.monotonic()
            outer.abort()  # Fail this one refresh after the artificial delay.
            return ComputePathToPose.Result()
        if outer.is_cancel_requested:
            outer.canceled()
        elif reply.status == GoalStatus.STATUS_SUCCEEDED:
            outer.succeed()
        else:
            outer.abort()
        return reply.result

    def tick(self):
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        dt = min(now-self.last_tick, .15)
        self.last_tick = now
        v, w = self.speed if not self.fixed_odom and now-self.last_velocity < .3 else (0., 0.)
        x, y, yaw = self.pose
        # Constant-twist unicycle integration; the controller enforces forward Ackermann limits.
        if abs(w) > 1e-9:
            x += v / w * (math.sin(yaw+w*dt)-math.sin(yaw))
            y += v / w * (math.cos(yaw)-math.cos(yaw+w*dt))
        else:
            x += dt*v*math.cos(yaw)
            y += dt*v*math.sin(yaw)
        self.pose = [x, y, yaw+w*dt]
        self.poses_sent.append((stamp.sec*10**9+stamp.nanosec,tuple(self.pose)))
        base = transform(ODOM, BASE, self.pose, stamp)
        self.cache["tf"].publish(TFMessage(transforms=[base]))
        odom = Odometry()
        odom.header, odom.child_frame_id = base.header, BASE
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = base.transform.rotation
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
        self.cache["odom"].publish(odom)
        if now >= self.next_static:
            self.next_static = now+2.
            if self.allow_static_map:
                self.static.header.stamp = stamp
                self.cache["static_map"].publish(self.static)
                if self.first_static_ns is None:
                    self.first_static_ns = stamp_ns(self.static.header)
            offset = transform(PRIOR, ODOM, (0., 0., 0.), stamp)
            self.cache["tf_static"].publish(TFMessage(transforms=[offset]))
        if now >= self.next_grid:
            self.next_grid = now+.09
            if self.local_on:
                self.local.header.stamp = stamp
                self.cache["local_obstacles"].publish(self.local)
            self.global_.header.stamp = stamp
            self.cache["global_obstacles"].publish(self.global_)

    def on_planner_status(self, msg):
        for status in msg.status_list:
            t = status.goal_info.stamp
            ns = t.sec*10**9+t.nanosec
            if ns not in self.plan_starts:
                sample = next(((s,p) for s,p in reversed(self.poses_sent) if s<=ns), None)
                if sample is not None:
                    self.plan_starts[ns] = dict(stamp_ns=ns, tf_stamp_ns=sample[0], pose=sample[1])

    def on_plan(self, msg):
        self.paths.append((time.monotonic(), stamp_ns(msg.header),
                           [(p.pose.position.x, p.pose.position.y) for p in msg.poses]))

    def on_cycle(self, msg):
        cycle = json.loads(msg.data)
        if cycle["instance_id"] != self.stack.instance_id:
            raise AssertionError("Foreign controller instance in isolated domain")
        if self.cycles and cycle["sequence"] <= self.cycles[-1][1]["sequence"]:
            raise AssertionError("Non-monotonic local solve sequence")
        v, w = cycle["control"]
        if (not all(map(math.isfinite, (v, w))) or v < -1e-6 or v > self.motion["max_speed"]+1e-5
                or abs(w) > self.motion["max_yaw_rate"]+1e-5
                or abs(w)*self.motion["min_turning_radius"] > v+1e-5):
            raise AssertionError(f"Out-of-profile control {cycle['control']}")
        if cycle["state"] == "tracking":
            if (cycle["frame_id"] != ODOM or len(cycle["trajectory"]) < 2
                    or not 0 < cycle["input_stamp_ns"] <= cycle["stamp_ns"] or not cycle["path_stamp_ns"]):
                raise AssertionError("Unattributed tracking solve")
        cycle["replay_receipt_latency_s"] = (self.get_clock().now().nanoseconds-cycle["stamp_ns"])/1e9
        self.cycles.append((time.monotonic(), cycle))

    def matched_commands(self, cycles):
        # ControllerServer publishes Twist separately, with no header or solve id in Humble.
        return sum(any(abs(t-stamp)<.25 and abs(v-cycle["control"][0])<1e-8
                       and abs(w-cycle["control"][1])<1e-8 for stamp,v,w in self.twists)
                   for t,cycle in cycles)

    def on_twist(self, msg):
        self.last_velocity = time.monotonic()
        self.speed = msg.linear.x, msg.angular.z
        self.twists.append((self.last_velocity, *self.speed))

    def until(self, predicate, seconds, label):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            self.stack.check()
            rclpy.spin_once(self, timeout_sec=.025)
            value = predicate()
            if value:
                return value
        last = self.cycles[-1][1] if self.cycles else {}
        raise TimeoutError(f"{label} ({seconds:g}s), pose={self.pose}, plans={len(self.paths)} "
                           f"cycles={len(self.cycles)}, last={last.get('state')}/{last.get('control')}")

    def pump(self, seconds):
        end = time.monotonic()+seconds
        self.until(lambda: time.monotonic() >= end, seconds+.5, "pump")

    def get(self, future, seconds, label):
        self.until(future.done, seconds, label)
        return future.result()

    def wait_active(self, client, name):
        self.until(client.service_is_ready, 18., f"{name} lifecycle discovery")
        deadline = time.monotonic()+45.
        while time.monotonic() < deadline:
            reply = self.get(client.call_async(GetState.Request()), 5., f"{name} lifecycle state")
            if reply.current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            self.pump(.25)
        raise TimeoutError(f"{name} lifecycle activation")

    def ready(self):
        if self.late_static_map:
            planner_state = self.create_client(GetState, "planner_server/get_state")
            self.wait_active(planner_state, "Planner Server")
            assert self.first_static_ns is None, "Static map escaped before Planner Server activation"
            self.planner_active_ns = self.get_clock().now().nanoseconds
            self.allow_static_map = True
            self.next_static = 0.
            self.until(lambda:self.first_static_ns is not None, 2., "first delayed static map")
            assert self.first_static_ns >= self.planner_active_ns
        self.wait_active(self.active_state, "BT Navigator")
        self.until(lambda: self.nav.server_is_ready() and self.planner.server_is_ready(), 8., "actions")
        self.pump(1.)

    def goal(self, x, y, yaw=0.):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = PRIOR, self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return p

    def set_limit(self, speed):
        self.until(lambda:self.limit_pub.get_subscription_count()>0, 3., "speed limit topic discovery")
        message = SpeedLimit()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = BASE
        message.percentage, message.speed_limit = False, speed
        self.limit_pub.publish(message)
        self.pump(.2)

    def navigate(self, x=7., y=0., yaw=0., relay=False):
        nav = NavigateToPose.Goal()
        nav.pose = self.goal(x, y, yaw)
        if relay:
            nav.behavior_tree = str(self.relay_tree)
        self.sent_goal_at = time.monotonic()
        self.sent_goal_xy = (x,y)
        handle = self.get(self.nav.send_goal_async(nav), 5., "NavigateToPose acceptance")
        if not handle.accepted:
            raise AssertionError("NavigateToPose rejected")
        self.nav_handle, self.result = handle, handle.get_result_async()

    def cancel(self):
        if self.result is None or self.result.done():
            return
        reply = self.get(self.nav_handle.cancel_goal_async(), 4., "cancel acknowledgment")
        if not reply.goals_canceling:
            raise AssertionError("Action did not acknowledge cancellation")
        status = self.get(self.result, 5., "cancel result").status
        if status != GoalStatus.STATUS_CANCELED:
            raise AssertionError(f"Unexpected cancel status {status}")

    def moving(self, index):
        def tracked():
            plans = {s:path[-1] for t,s,path in self.paths if t>=self.sent_goal_at and path}
            stamps = {s for s,end in plans.items() if math.dist(end,self.sent_goal_xy)<1e-4}
            if self.result.done():
                selected = [(c["path_stamp_ns"],c["state"]) for _,c in self.cycles[index:]][-4:]
                raise AssertionError(f"Goal {self.sent_goal_xy} ended with status {self.result.result().status} "
                                     f"before fresh tracking. Current plans {plans}, selected {selected}")
            return any(c["state"] == "tracking" and c["control"][0]>.005 and c["path_stamp_ns"] in stamps
                       for _, c in self.cycles[index:])
        self.until(tracked, 12., "fresh forward plan-bound control")

    def must_zero(self, since, duration, require_output=True):
        self.pump(duration)
        twists = [v for t, v, w in self.twists if t >= since and abs(v)+abs(w) > 1e-5]
        moving = [c["sequence"] for t, c in self.cycles if t >= since and sum(map(abs, c["control"])) > 1e-5]
        if twists or moving:
            raise AssertionError(f"Nonzero after stop: {len(twists)} Twist, {len(moving)} control cycles")
        if require_output:
            assert any(t >= since for t,_,_ in self.twists), "Controller emitted no stopping Twist"
            assert any(t >= since and c["state"]=="waiting" for t,c in self.cycles), "Missing fresh wait cycle"

    def scenario(self, case):
        self.reset()
        self.pump(1.2)
        index, plans = len(self.cycles), len(self.paths)
        if case == "plan":
            return self.check_plan(index)
        targets = {"oriented_goal": (1., .65, .72), "arrival": (-.25, 0., 0.),
                   "already_at_goal": tuple(self.pose)}
        target = targets.get(case, (7., 0., 0.))
        self.fixed_odom = case in ("standstill", "speed_limit")
        if case == "speed_limit":
            self.set_limit(.08)
        try:
            begin = time.monotonic()
            self.navigate(*target, relay=case == "slow_planner")
            if case == "already_at_goal":
                result = self.get(self.result, 5., "initial pose already satisfies goal")
                assert result.status == GoalStatus.STATUS_SUCCEEDED, f"Terminal status {result.status}"
                self.must_zero(begin, .35, require_output=False)
                return dict(initial_pose=target, final_pose=self.pose, nonzero_commands=0)
            self.moving(index)
            if case in targets:
                return self.check_arrival(target)
            checks = {
                "speed_limit": (self.check_speed_limit, (index,)),
                "standstill": (self.check_standstill, (index,)),
                "crossing": (self.check_crossing, ()),
                "reroute": (self.check_reroute, (index, plans)),
                "slow_planner": (self.check_slow_planner, ()),
                "stale": (self.check_stale, (index,)),
                "cancel": (self.check_cancel, ()),
                "blocked": (self.check_blocked, ()),
            }
            check, args = checks[case]
            return check(*args)
        finally:
            if case == "speed_limit":
                self.set_limit(0.)

    def check_plan(self, index):
        msg = ComputePathToPose.Goal()
        msg.goal, msg.planner_id = self.goal(7., 0.), "GridBased"
        goal = self.get(self.planner.send_goal_async(msg), 4., "plan acceptance")
        if not goal.accepted:
            raise AssertionError("ComputePathToPose rejected")
        result = self.get(goal.get_result_async(), 8., "plan result")
        path = result.result.path
        assert result.status == GoalStatus.STATUS_SUCCEEDED and len(path.poses)>2
        assert path.header.frame_id == PRIOR and len(self.cycles) == index
        return {"path_poses": len(path.poses)}

    def check_speed_limit(self, index):
        try:
            self.pump(.95)
            capped = [c for _,c in self.cycles[index:] if c["state"]=="tracking"]
            peak = max(c["control"][0] for c in capped)
            projected = max(math.hypot(b[0]-a[0],b[1]-a[1])/.1 for c in capped
                            for a,b in zip(c["trajectory"],c["trajectory"][1:]))
        finally:
            self.set_limit(0.)
        resumed = len(self.cycles)
        self.until(lambda:any(c["control"][0]>.20 for _,c in self.cycles[resumed:]), 2., "release absolute cap")
        assert .005 < peak <= .080001 and projected <= .080001, (peak,projected)
        return dict(limit_mps=.08, max_selected_mps=peak, max_projected_mps=projected,
                    resumed_mps=self.cycles[-1][1]["control"][0])

    def check_standstill(self, index):
        self.pump(1.7)
        selected = [(t,c["control"][0]) for t,c in self.cycles[index:] if c["state"]=="tracking"]
        start = selected[0][0]
        data = dict(first_speed=selected[0][1], fixed_pose=list(self.pose),
                    peak_at_1s=max(v for t,v in selected if t-start<=1.05),
                    peak_at_1_5s=max(v for t,v in selected if t-start<=1.55),
                    peak=max(v for t,v in selected))
        front = self.pose[0]+self.nose
        self.set_obstacles([(front-.09,front+.2,-.9,.9)], [])
        before_stop = len(self.cycles)
        self.until(lambda:any(c["state"]=="waiting" and c["control"]==[0.,0.]
                              for _,c in self.cycles[before_stop:]), 3., "standstill obstruction stop")
        self.must_zero(time.monotonic()+.15, .6)
        data["obstacle_stop"] = True
        after_hold = len(self.cycles)
        self.set_obstacles([], [])
        self.moving(after_hold)
        first = next((t,c) for t,c in self.cycles[after_hold:] if c["state"]=="tracking" and c["control"][0]>.005)
        data["first_speed_after_stop"] = first[1]["control"][0]
        self.pump(3.2)
        late = [c["control"][0] for t,c in self.cycles[after_hold:] if t-first[0]>2.85 and c["state"]=="tracking"]
        assert late, "No measured-velocity control after bounded startup window"
        data["stalled_peak_after_2_85s"] = max(late)
        assert data["first_speed_after_stop"] <= self.motion["max_acceleration"]*.1+1e-5, data
        assert data["stalled_peak_after_2_85s"] <= self.motion["max_acceleration"]*.1+1e-5, data
        assert data["first_speed"] <= self.motion["max_acceleration"]*.1+1e-5, data
        assert data["peak_at_1_5s"] >= .20, data
        return data

    def check_arrival(self, target):
        result = self.get(self.result, 36., "arrival")
        error = math.hypot(self.pose[0]-target[0], self.pose[1]-target[1])
        yaw_error = math.remainder(self.pose[2]-target[2], 2*math.pi)
        assert result.status == GoalStatus.STATUS_SUCCEEDED, f"Unexpected terminal status {result.status}"
        assert error <= self.motion["goal_position_tolerance"]+1e-3, (
            f"Position error {error:.4f} m for pose {self.pose}, requested {target}, "
            f"final path endpoint {self.paths[-1][2][-1]}")
        assert abs(yaw_error) <= self.motion["goal_yaw_tolerance"], f"Yaw error {yaw_error:.3f}rad"
        assert math.dist(self.paths[-1][2][-1],target[:2])<1e-4, "Smac path endpoint diverges from requested goal"
        return dict(final_pose=self.pose, position_error_m=error, yaw_error_rad=yaw_error, path_end=self.paths[-1][2][-1])

    def check_crossing(self):
        # A crossing object spans the forward footprint boundary; the global route remains open.
        front = self.pose[0]+self.nose
        self.set_obstacles([(front-.09,front+.20,-.9,.9)], [])
        begin = time.monotonic()
        self.until(lambda:any(t>begin and c["state"]=="waiting" and c["control"] == [0.,0.]
                              for t,c in self.cycles), 4., "pedestrian stop")
        self.must_zero(time.monotonic()+.15, .7)
        assert not self.result.done()
        resume = len(self.cycles)
        self.set_obstacles([], [])
        self.moving(resume)
        return dict(resume_sequence=self.cycles[-1][1]["sequence"])

    def check_reroute(self, index, plans):
        wall = [(2.7,3.1,-1.7,1.7)]
        assert any(path and max(y for _,y in path)<1.5 for _,_,path in self.paths[plans:])
        stamp = time.monotonic()
        begin_ns = self.get_clock().now().nanoseconds
        origin_pose = tuple(self.pose)
        self.set_obstacles(wall,wall)
        # Retain the exact generated inputs and the first global master grid with the closure.
        # The service call is read-only; odom and local control keep advancing while it resolves.
        capture = self.stack.root/"checks/reroute-evidence"
        capture.mkdir(parents=True, exist_ok=True)
        stem = f"{self.stack.instance_id}-{index}"
        live_map = None
        deadline = time.monotonic()+1.7
        while time.monotonic()<deadline:
            self.pump(.12)
            reply = self.get(self.costmap_service.call_async(GetCostmap.Request()), 1., "read global costmap")
            live_map = reply.map
            info = live_map.metadata
            cx = math.floor((2.9-info.origin.position.x)/info.resolution)
            cy = math.floor((0.-info.origin.position.y)/info.resolution)
            if 0 <= cx < info.size_x and 0 <= cy < info.size_y and live_map.data[cy*info.size_x+cx] == 254:
                break
        maps = capture/(stem+".npz")
        np.savez_compressed(maps, static=np.asarray(self.static.data).reshape(self.static.info.height,-1),
            global_obstacles=np.asarray(self.global_.data).reshape(self.global_.info.height,-1),
            global_master=np.asarray(live_map.data).reshape(info.size_y,info.size_x))
        settings = yaml.safe_load((Path(self.stack.temp.name)/"servers.yaml").read_text())
        planner_cfg = settings[NS+"/planner_server"]["ros__parameters"]["GridBased"]
        metadata = dict(grid=str(maps), planner_parameters=planner_cfg, global_resolution=info.resolution,
            global_origin=[info.origin.position.x,info.origin.position.y],
            observed_wall_pose=origin_pose, observed_wall_stamp_ns=begin_ns,
            map_stamp_ns=stamp_ns(live_map.header), goal=[7.,0.,0.])
        def save_events():
            metadata["planner_goal_accepts"] = [v for t,v in self.plan_starts.items() if t>=begin_ns]
            (capture/(stem+".json")).write_text(json.dumps(metadata,indent=2)+"\n")
        save_events()
        def detours():
            return {s:path for t,s,path in self.paths if t>stamp and
                    any(2.6<x<3.2 and y>2.2 for x,y in path)}
        try:
            routes = self.until(detours, 15., "new path around partition")
        except TimeoutError as exc:
            raise AssertionError(f"{exc}. Saved grid and start poses at {capture/stem}") from exc
        finally:
            save_events()
        path = next(iter(routes.values()))
        self.until(lambda:any(c["path_stamp_ns"] in detours() and c["control"][0]>.001
                              for _,c in self.cycles[index:]), 8., "tracking rerouted path")
        return dict(max_y_m=max(y for _,y in path), path_poses=len(path))

    def check_slow_planner(self):
        self.delayed_at = self.released_at = 0.
        self.delay_next = True
        self.until(lambda: self.delayed_at>0., 4., "intercept next actual Smac result")
        frozen = self.delayed_at
        old_path = self.cycles[-1][1]["path_stamp_ns"]
        try:
            self.pump(2.15)
        finally:
            self.delay_hold.set_result(True)
        end = time.monotonic()
        tracked = [(t,c) for t,c in self.cycles if frozen+.1<t<end and c["state"]=="tracking"
                   and c["control"][0]>.001 and c["path_stamp_ns"]==old_path]
        metrics = timings(tracked)
        gaps = np.diff([frozen+.1, *(t for t,_ in tracked), end])
        assert len(tracked)>=5 and max(gaps)<.8, f"Local starvation: {metrics}"
        self.until(lambda:self.released_at>0. and any(c["path_stamp_ns"]!=old_path and c["state"]=="tracking"
                   for t,c in self.cycles if t>self.released_at), 7., "follow path from subsequent successful refresh")
        return dict(result_delay_s=end-frozen, fault="one_failed_global_refresh", **metrics)

    def check_stale(self, index):
        self.local_on = False
        last = self.local.header.stamp
        expiry = last.sec + last.nanosec/1e9 + 1.
        self.until(lambda: self.get_clock().now().nanoseconds/1e9 >= expiry+.19, 2.2, "evidence TTL")
        self.must_zero(time.monotonic(), .65)
        last_positive = max(c["stamp_ns"]/1e9 for _,c in self.cycles[index:] if c["control"][0]>.001)
        assert last_positive <= expiry, f"Positive solve emitted after observation TTL by {last_positive-expiry:g}s"
        assert not self.result.done()
        resumed = len(self.cycles)
        self.local_on = True
        self.moving(resumed)
        return {"last_positive_before_expiry_s": expiry-last_positive, "resumed": True}

    def check_cancel(self):
        self.cancel()
        self.pump(.2)
        self.must_zero(time.monotonic(), 1.2, require_output=False)
        return {"action_status": "CANCELED", "no_motion_after_result_s": 1.2}

    def check_blocked(self):
        # Close both sides of the arena and inject a local blocker at the current footprint.
        local = [(self.pose[0]+self.nose-.09,self.pose[0]+self.nose+.2,-1.8,6.)]
        wall = [(1.1,1.7,-1.8,6.)]
        self.set_obstacles(local,wall)
        begin = time.monotonic()
        self.until(lambda:any(t>begin and c["state"]=="waiting" for t,c in self.cycles), 4., "blocked stop")
        self.must_zero(time.monotonic()+.2, .8)
        result = self.get(self.result, self.stack.recovery_seconds+6., "bounded unrecoverable blockage")
        assert result.status == GoalStatus.STATUS_ABORTED
        return dict(action_status="ABORTED", elapsed_s=time.monotonic()-begin)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=WORKSPACE)
    parser.add_argument("--case", choices=SCENARIOS, action="append")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--late-static-map", action="store_true",
                        help="hold the 0.10 m static map until Planner Server is active; TF and odom stay live")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "87" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("Source native_nav2_env.sh with WALKER_NATIVE_DOMAIN_ID=87 in a fresh shell")
    root = args.root.resolve()
    if root != WORKSPACE and WORKSPACE not in root.parents:
        parser.error("--root must be inside the isolated native-nav2-dev workspace")
    output = (args.output or root/".runtime"/"direct-replay-results.json").resolve()
    if WORKSPACE not in output.parents:
        parser.error("--output must be inside the isolated workspace")
    if not __debug__:
        parser.error("Replay assertions require a Python interpreter without -O")
    profile = json.loads((root/"config/navigation.json").read_text())
    cases = args.case or SCENARIOS
    (root/".runtime").mkdir(exist_ok=True)
    stack = NativeStack(root, NS, str(uuid.uuid4()))
    prefix = Path(get_package_prefix("walker_navigation"))
    identity = {}
    for path in (Path(__file__), Path(inspect.getfile(NativeStack)), root/"config/navigation.json",
                 prefix/"share/walker_navigation/behavior_trees/navigate.xml", prefix/"lib/libwalker_native_plugins.so",
                 prefix/"lib/libwalker_refresh_path_bt_node.so", root/"config/native-nav2-dependencies.json"):
        identity[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
    result = dict(domain=87, namespace=NS, instance=stack.instance_id, overlay=str(prefix),
                  native_stack_module=inspect.getfile(NativeStack), recovery_seconds=stack.recovery_seconds,
                  sha256=identity, cases={}, passed=False)
    rclpy.init()
    replay = Replay(stack, profile, args.late_static_map)
    try:
        stack.start()
        replay.ready()
        result["map_startup"] = dict(delayed=args.late_static_map, resolution_m=replay.static.info.resolution,
            observed_planner_active_ns=replay.planner_active_ns, first_static_published_ns=replay.first_static_ns)
        for name in cases:
            before = len(replay.cycles)
            try:
                metrics = replay.scenario(name)
                row = dict(passed=True, **metrics)
            except Exception as exc:
                row = dict(passed=False, error=f"{type(exc).__name__}: {exc}")
            key = name
            i = 1
            while key in result["cases"]:
                i += 1
                key = f"{name}-{i}"
            result["cases"][key] = row
            try:
                replay.cancel()
            except Exception as exc:
                row.update(passed=False, cancel_error=str(exc))
            new_cycles = replay.cycles[before:]
            row["all_cycles"] = timings(new_cycles)
            tracked = [row for row in new_cycles if row[1]["state"]=="tracking" and row[1]["control"][0]>.001]
            if tracked:
                paired = replay.matched_commands(tracked)
                row["forward_commands_matched"] = [paired, len(tracked)]
                if paired != len(tracked):
                    row.update(passed=False, pairing_error="Missing matching native Twist for selected control")
            print(f"REPLAY {name} {json.dumps(row)}", flush=True)
        result["passed"] = all(item["passed"] for item in result["cases"].values())
    except Exception as exc:
        result["startup_or_runtime_error"] = f"{type(exc).__name__}: {exc}"
        raise
    finally:
        stack.close()
        replay.tree_temp.cleanup()
        replay.destroy_node()
        rclpy.shutdown()
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
        print(f"REPLAY report {output}", flush=True)
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
