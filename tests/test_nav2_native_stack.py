import json
import os
import select
import subprocess
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/walker_navigation"))
from walker_navigation.native_stack import NativeStack, stack_parameters


class NativeStackTests(unittest.TestCase):
    def setUp(self):
        self.ns = "/walker_slam/navigation/native"
        self.p = json.loads((ROOT / "config/navigation.json").read_text())
        self.xml = ROOT / "src/walker_navigation/behavior_trees"
        self.params = stack_parameters(self.p, self.ns, "sample", self.xml, False)

    def settings(self, node):
        return self.params[f"{self.ns}/{node}"]["ros__parameters"]

    def test_controller_and_costmap_use_profile(self):
        c = self.settings("controller_server")
        self.assertEqual(c["FollowPath"]["vx_max"], self.p["motion"]["max_speed"])
        self.assertEqual(c["FollowPath"]["model_dt"] * c["FollowPath"]["time_steps"], 2.)
        self.assertEqual(c["goal_checker"]["xy_goal_tolerance"], self.p["motion"]["goal_position_tolerance"])
        local = self.settings("local_costmap/local_costmap")
        self.assertTrue(local["rolling_window"])
        for name in ("global_costmap", "local_costmap"):
            self.assertTrue(self.settings(f"{name}/{name}")["always_send_full_costmap"])
        planner = self.settings("planner_server")["GridBased"]
        self.assertEqual(planner["plugin"], "walker_navigation::GoalAnchoredSmac")
        self.assertEqual(json.loads(planner["profile_motion"])["min_turning_radius"],
                         self.p["motion"]["min_turning_radius"])
        self.assertEqual(local["width"], self.p["observation"]["window_m"])
        self.assertEqual(local["global_frame"], "walker_map")
        self.assertEqual(local["evidence"]["topic"], self.ns + "/local_obstacles")
        self.assertEqual(local["static_layer"]["map_topic"], self.ns + "/static_map")
        self.assertEqual(local["plugins"], ["static_layer", "evidence", "inflation_layer"])
        if self.p["motion"]["model"] == "diff_drive":
            self.assertEqual(c["FollowPath"]["motion_model"], "DiffDrive")
            self.assertIn("TwirlingCritic", c["FollowPath"]["critics"])
            self.assertNotIn("AckermannConstraints", c["FollowPath"])
            self.assertEqual(json.loads(c["FollowPath"]["profile_motion"])["model"], "diff_drive")
            self.assertIn("cost_travel_multiplier", planner)
        else:
            self.assertEqual(c["FollowPath"]["motion_model"], "Ackermann")

    @unittest.skipUnless(sys.platform == "linux" and hasattr(os, "pidfd_open"), "Linux process ownership")
    def test_server_exits_if_its_parent_is_killed(self):
        child = "import os,time; print(os.getpid(),flush=True); time.sleep(30)"
        code = (
            "import os, subprocess, sys, time; "
            "subprocess.Popen([sys.executable,'-m','walker_navigation.native_child',"
            "str(os.getpid()),sys.executable,'-c',sys.argv[1]]); time.sleep(30)"
        )
        env = dict(os.environ, PYTHONPATH=str(ROOT / "src/walker_navigation"))
        proc = subprocess.Popen([sys.executable, "-c", code, child], env=env,
                                stdout=subprocess.PIPE, text=True)
        try:
            self.assertTrue(select.select([proc.stdout], [], [], 4)[0])
            descendant = int(proc.stdout.readline())
            pidfd = os.pidfd_open(descendant)
            try:
                proc.kill()
                proc.wait(timeout=3)
                self.assertTrue(select.select([pidfd], [], [], 3)[0])
            finally:
                os.close(pidfd)
        finally:
            proc.kill()
            proc.wait()
            proc.stdout.close()

    def test_plan_transaction_and_unconfigured_actions(self):
        t = ET.parse(self.xml / "navigate.xml")
        self.assertEqual(t.find(".//WalkerGoalScope").attrib["goal"], "{goal}")
        save = t.find(".//WalkerRefreshPath")
        self.assertEqual(save.attrib["accepted"], "{path}")
        self.assertNotEqual(save.attrib["candidate"], save.attrib["accepted"])
        self.assertEqual(save.find("ComputePathToPose").attrib["path"], save.attrib["candidate"])
        self.assertEqual(t.find(".//FollowPath").attrib["path"], "{path}")
        self.assertTrue(set(("Spin", "BackUp", "ClearEntireCostmap")).isdisjoint(n.tag for n in t.iter()))

    def test_separate_processes_remap_absolute_and_relative_motion_topics(self):
        stack = NativeStack(ROOT, self.ns, "sample")
        commands = stack.commands("/tmp/parameters.yaml", lambda package, binary: f"/{package}/{binary}")
        self.assertEqual(len(commands), 4)
        for c in commands:
            self.assertIn("/cmd_vel:=" + self.ns + "/controller_twist", c)
            self.assertIn("cmd_vel:=" + self.ns + "/controller_twist", c)
            self.assertIn("/tf:=" + self.ns + "/tf", c)
        with self.assertRaises(ValueError):
            NativeStack(ROOT, "/", "sample")


if __name__ == "__main__":
    unittest.main()
