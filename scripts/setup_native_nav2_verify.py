#!/usr/bin/env python3
"""Verify the isolated overlay without creating a ROS node or contacting any graph."""
import ctypes
import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
from rclpy.type_support import check_for_type_support


def main():
    prefix = Path(os.environ["WALKER_NATIVE_PREFIX"]) / "opt/ros/humble"
    servers = {
        "nav2_planner": "planner_server",
        "nav2_controller": "controller_server",
        "nav2_bt_navigator": "bt_navigator",
        "nav2_behaviors": "behavior_server",
        "nav2_lifecycle_manager": "lifecycle_manager",
    }
    for name, executable in servers.items():
        if Path(get_package_prefix(name)).resolve() != prefix.resolve():
            raise RuntimeError(f"{name}: ament did not resolve the isolated prefix")
        listing = subprocess.check_output(["ros2", "pkg", "executables", name], text=True).splitlines()
        if f"{name} {executable}" not in listing:
            raise RuntimeError(f"Missing ros2 executable {name} {executable}")
        binary = prefix / "lib" / name / executable
        linkage = subprocess.check_output(["ldd", "-r", binary], stderr=subprocess.STDOUT, text=True)
        errors = [line for line in linkage.splitlines() if "not found" in line or "undefined symbol" in line]
        if errors:
            raise RuntimeError(f"{binary}: " + "\n".join(errors))
        print(f"{name} {executable}: OK")

    libraries = sorted((prefix / "lib").glob("*.so"))
    for library in libraries:
        ctypes.CDLL(str(library), os.RTLD_NOW)
    for action in (ComputePathToPose, FollowPath, NavigateToPose):
        check_for_type_support(action)
    print(f"Loaded {len(libraries)} ROS libraries and three action type supports")


if __name__ == "__main__":
    main()
