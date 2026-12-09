"""Run the native navigation servers under a private ROS namespace."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from .geometry import footprint, validate_profile

NAMESPACE = "/walker_slam/navigation/native"
SERVERS = (("nav2_planner", "planner_server"), ("nav2_controller", "controller_server"),
           ("nav2_bt_navigator", "bt_navigator"), ("nav2_lifecycle_manager", "lifecycle_manager"))


def stack_parameters(profile, namespace, instance_id, tree_dir, use_sim_time=False,
                     recovery_seconds=15.0):
    validated = validate_profile(profile)
    if validated["missing"]:
        raise ValueError("Navigation profile is incomplete")
    profile = validated["config"]
    m = profile["motion"]
    if not math.isfinite(recovery_seconds) or recovery_seconds <= 0:
        raise ValueError("Recovery time must be positive")
    result = {}

    def put(name, **params):
        result[f"{namespace}/{name}"] = {"ros__parameters": dict(use_sim_time=use_sim_time, **params)}

    for local in (False, True):
        name = "local_costmap" if local else "global_costmap"
        size = profile["observation"]["window_m"]
        if local and int(size) != size:
            raise ValueError("Humble costmap width and height require whole meters")
        params = dict(global_frame="walker_map" if local else "walker_prior_map",
                      robot_base_frame="walker_nav_base", rolling_window=local,
                      update_frequency=10.0 if local else 2.0, publish_frequency=2.0,
                      always_send_full_costmap=True, resolution=.05, track_unknown_space=True, transform_tolerance=.95,
                      footprint=json.dumps(footprint(profile)), footprint_padding=0.,
                      plugins=["static_layer", "evidence", "inflation_layer"],
                      static_layer=dict(plugin="nav2_costmap_2d::StaticLayer",
                                        map_topic=namespace + "/static_map", map_subscribe_transient_local=True,
                                        footprint_clearing_enabled=False),
                      evidence=dict(plugin="walker_navigation::EvidenceLayer",
                                    topic=namespace + ("/local_obstacles" if local else "/global_obstacles")),
                      inflation_layer=dict(plugin="nav2_costmap_2d::InflationLayer",
                                           inflation_radius=(.50 if local else 3.),
                                           cost_scaling_factor=(5. if local else 3.)))
        if local:
            params.update(width=int(size), height=int(size))
        put(f"{name}/{name}", **params)

    allow_in_place = m.get("model") == "diff_drive"
    if allow_in_place:
        put("planner_server", planner_plugins=["GridBased"], expected_planner_frequency=1.,
            GridBased=dict(plugin="walker_navigation::GoalAnchoredSmac", profile_motion=json.dumps(m),
                           allow_unknown=False, downsample_costmap=False,
                           tolerance=m["goal_position_tolerance"], max_iterations=100000, max_planning_time=1.8,
                           cost_travel_multiplier=2.5, use_final_approach_orientation=False, smooth_path=True))
    else:
        put("planner_server", planner_plugins=["GridBased"], expected_planner_frequency=1.,
            GridBased=dict(plugin="walker_navigation::GoalAnchoredSmac", profile_motion=json.dumps(m), motion_model_for_search="DUBIN",
                           minimum_turning_radius=m["min_turning_radius"], angle_quantization_bins=72,
                           allow_unknown=False, allow_reverse_expansion=False, smooth_path=False,
                           tolerance=m["goal_position_tolerance"], max_iterations=100000, max_planning_time=1.8,
                           cost_penalty=3.5, change_penalty=.35, non_straight_penalty=1.35))
    motion = {key: float(value) for key, value in m.items() if key != "model"}
    motion["model"] = m.get("model", "forward_arc")
    follow_path = dict(plugin="walker_navigation::ForwardController", instance_id=instance_id, transform_tolerance=.95,
                       profile_motion=json.dumps(motion), model_dt=.1, time_steps=20, batch_size=256,
                       iteration_count=2, retry_attempt_limit=1,
                       motion_model="DiffDrive" if allow_in_place else "Ackermann",
                       vx_min=0., vx_max=m["max_speed"], wz_max=m["max_yaw_rate"], vy_max=0.,
                       vx_std=min(m["max_speed"]*.4, m["max_acceleration"]*.1),
                       wz_std=min(m["max_yaw_rate"]*.5, m["max_yaw_acceleration"]*.2),
                       gamma=.00001, prune_distance=profile["observation"]["window_m"]/2)
    if allow_in_place:
        follow_path.update(
            critics=["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                     "PathFollowCritic", "PathAlignCritic", "PathAngleCritic", "PreferForwardCritic", "TwirlingCritic"],
            CostCritic=dict(consider_footprint=True, cost_weight=1.5),
            GoalCritic=dict(threshold_to_consider=.45, cost_weight=5.),
            GoalAngleCritic=dict(threshold_to_consider=.45, cost_weight=8.),
            PathAlignCritic=dict(offset_from_furthest=4, threshold_to_consider=.30, cost_weight=14.),
            PathFollowCritic=dict(offset_from_furthest=5, threshold_to_consider=.35, cost_weight=8.),
            PathAngleCritic=dict(max_angle_to_furthest=.55, threshold_to_consider=.30, cost_weight=4., forward_preference=True),
            PreferForwardCritic=dict(threshold_to_consider=.35, cost_weight=5.),
            TwirlingCritic=dict(cost_weight=2.),
        )
    else:
        follow_path.update(
            AckermannConstraints=dict(min_turning_r=m["min_turning_radius"]),
            critics=["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic",
                     "PathFollowCritic", "PathAlignCritic", "PathAngleCritic", "PreferForwardCritic"],
            CostCritic=dict(consider_footprint=True, cost_weight=1.5),
            GoalCritic=dict(threshold_to_consider=.35),
            PathAlignCritic=dict(offset_from_furthest=2, threshold_to_consider=.25, cost_weight=20.),
            PathFollowCritic=dict(offset_from_furthest=3, threshold_to_consider=.35, cost_weight=10.),
            PathAngleCritic=dict(max_angle_to_furthest=.45, threshold_to_consider=.25),
        )
    put("controller_server", controller_frequency=10., odom_topic=namespace + "/odom",
        min_x_velocity_threshold=.001, min_y_velocity_threshold=.001, min_theta_velocity_threshold=.001,
        progress_checker_plugin="progress_checker", goal_checker_plugins=["goal_checker"],
        controller_plugins=["FollowPath"], failure_tolerance=0.,
        progress_checker=dict(plugin="nav2_controller::SimpleProgressChecker",
                              required_movement_radius=.10, movement_time_allowance=recovery_seconds),
        goal_checker=dict(plugin="nav2_controller::SimpleGoalChecker", stateful=False,
                          xy_goal_tolerance=m["goal_position_tolerance"], yaw_goal_tolerance=m["goal_yaw_tolerance"]),
        FollowPath=follow_path)
    put("bt_navigator", global_frame="walker_prior_map", robot_base_frame="walker_nav_base", transform_tolerance=.95,
        odom_topic=namespace + "/odom", bt_loop_duration=10, default_server_timeout=300,
        walker_recovery_seconds=recovery_seconds,
        default_nav_to_pose_bt_xml=str(tree_dir / "navigate.xml"),
        default_nav_through_poses_bt_xml=str(tree_dir / "unsupported.xml"),
        plugin_lib_names=["nav2_compute_path_to_pose_action_bt_node", "nav2_follow_path_action_bt_node",
                          "nav2_pipeline_sequence_bt_node", "walker_refresh_path_bt_node"])
    put("lifecycle_manager", autostart=True, node_names=[name for _, name in SERVERS[:-1]],
        attempt_respawn_reconnection=False, bond_timeout=4.)
    return result


class NativeStack:
    def __init__(self, root, namespace, instance_id, use_sim_time=False, recovery_seconds=15.):
        if not re.fullmatch(r"/(?:[A-Za-z_]\w*/)*[A-Za-z_]\w*", namespace) or not instance_id:
            raise ValueError("Native stack requires a private namespace and instance identity")
        self.root = Path(root)
        self.namespace = namespace
        self.instance_id = instance_id
        self.use_sim_time = use_sim_time
        self.recovery_seconds = recovery_seconds
        self.children = []
        self.temp = None

    def commands(self, params_file, locate):
        ns = self.namespace
        remaps = ["/tf:=" + ns + "/tf", "/tf_static:=" + ns + "/tf_static",
                  "/cmd_vel:=" + ns + "/controller_twist", "cmd_vel:=" + ns + "/controller_twist"]
        return [[str(locate(package, name)), "--ros-args", "-r", f"__ns:={ns}", "--params-file",
                 str(params_file), *(arg for rule in remaps for arg in ("-r", rule))]
                for package, name in SERVERS]

    def start(self):
        import yaml
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        if self.children:
            raise RuntimeError("Native stack already started")
        profile = json.loads((self.root / "config/navigation.json").read_text())
        trees = Path(get_package_share_directory("walker_navigation")) / "behavior_trees"
        params = stack_parameters(profile, self.namespace, self.instance_id, trees, self.use_sim_time,
                                  self.recovery_seconds)
        runtime = self.root / ".runtime"
        runtime.mkdir(exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(dir=runtime, prefix="native-stack-")
        try:
            file = Path(self.temp.name) / "servers.yaml"
            file.write_text(yaml.safe_dump(params, allow_unicode=True))
            def locate(package, program):
                return Path(get_package_prefix(package)) / "lib" / package / program
            child_env = dict(os.environ, OMP_NUM_THREADS="1")
            for idx, command in enumerate(self.commands(file, locate)):
                if idx > 0:
                    time.sleep(0.4)
                niceness = 15 if "planner_server" in Path(command[0]).name else 5
                self.children.append(subprocess.Popen(
                    [sys.executable, "-m", "walker_navigation.native_child", str(os.getpid()), *command],
                    env=child_env, preexec_fn=(lambda n=niceness: os.nice(n))))
            self.check()
        except BaseException:
            self.close()
            raise

    def check(self):
        for child in self.children:
            code = child.poll()
            if code is not None:
                raise RuntimeError(f"{Path(child.args[4]).name} exited with code {code}")

    def close(self):
        for sig, wait in ((signal.SIGINT, 3.), (signal.SIGTERM, 1.), (signal.SIGKILL, 1.)):
            pending = [p for p in reversed(self.children) if p.poll() is None]
            if not pending:
                break
            for proc in pending:
                try:
                    proc.send_signal(sig)
                except ProcessLookupError:
                    pass
            deadline = time.monotonic() + wait
            for proc in pending:
                try:
                    proc.wait(timeout=max(0., deadline-time.monotonic()))
                except subprocess.TimeoutExpired:
                    pass
        self.children.clear()
        if self.temp:
            self.temp.cleanup()
            self.temp = None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("/mnt/walker-slam"))
    parser.add_argument("--namespace", default=NAMESPACE)
    parser.add_argument("--instance-id", required=True)
    parser.add_argument("--use-sim-time", action="store_true")
    args = parser.parse_args()
    stack = NativeStack(args.root, args.namespace, args.instance_id, args.use_sim_time)
    stopped = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopped.set())
    try:
        stack.start()
        while not stopped.wait(.25):
            stack.check()
    finally:
        stack.close()


if __name__ == "__main__":
    main()
