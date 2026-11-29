"""Exercise the real Workbench action guards without starting ROS or hardware."""
import json
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch

import workbench_server as wb


class PrototypeApiContractTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.maps = Path(self.tmp.name)
        self.maps_patch = patch.object(wb, "MAPS", self.maps)
        self.maps_patch.start()
        self.state = wb.Workbench()
        self.spawn_patch = patch.object(
            self.state, "spawn", side_effect=AssertionError("Hardware must not start")
        )
        self.spawn_patch.start()
        (self.maps / "sample.pcd").write_text("fixture")

    def tearDown(self):
        self.spawn_patch.stop()
        self.maps_patch.stop()
        self.tmp.cleanup()

    def ready(self):
        self.state.mode = "localizing"
        self.state.navigation = dict(started=True, path=[], goal=None, stamp=0)
        self.state.localization = dict(
            accepted=True, stamp=time.time(), fitness=0.92,
            transform=[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
        )
        self.state.telemetry.update(pose={"position": [0, 0, 0]},
                                    odom_stamp=time.time())

    def test_goal_requires_navigation_and_fresh_localization(self):
        goal = dict(x=1, y=2, z=0, yaw=90)
        with self.assertRaises(ValueError):
            self.state.action("nav_goal", goal)
        self.ready()
        self.state.localization["accepted"] = False
        with self.assertRaises(ValueError):
            self.state.action("nav_goal", goal)
        self.state.localization.update(accepted=True, stamp=time.time()-6)
        with self.assertRaises(ValueError):
            self.state.action("nav_goal", goal)
        self.state.localization["stamp"] = time.time()
        self.state.action("nav_goal", goal)
        self.assertEqual(self.state.ros_commands[-1], ("goal", [1, 2, 0, 90]))
        self.assertEqual(self.state.navigation["path"], [])

    def test_execute_requires_received_path_and_fresh_localization(self):
        self.ready()
        with self.assertRaises(ValueError):
            self.state.action("nav_execute", {})
        self.state.navigation["path"] = [[0, 0, 0], [1, 2, 0]]
        self.state.localization["stamp"] = time.time()-6
        with self.assertRaises(ValueError):
            self.state.action("nav_execute", {})
        self.state.localization["stamp"] = time.time()
        self.state.action("nav_execute", {})
        self.assertEqual(self.state.ros_commands[-1], ("execute", None))

    def test_manual_and_autonomous_are_mutually_exclusive(self):
        self.ready()
        self.state.navigation.update(manual=True, path=[[0, 0, 0], [1, 0, 0]])
        for action in ("nav_goal", "nav_execute"):
            with self.assertRaises(ValueError):
                self.state.action(action, {})

    def test_stop_queues_software_stop_without_stopping_mapping(self):
        self.state.mode = "mapping"
        self.state.navigation["manual"] = True
        self.state.manual_deadline = time.monotonic()+3
        self.state.action("nav_stop", {})
        self.assertEqual(self.state.ros_commands[-1], ("stop", None))
        self.assertEqual(self.state.mode, "mapping")
        self.assertFalse(self.state.navigation["manual"])
        self.assertEqual(self.state.manual_deadline, 0)

    def test_no_pause_resume_pose_storage_or_hot_mode_api(self):
        for action in ("pause", "resume", "save_pose", "rename_project",
                       "set_avoidance", "set_speed"):
            with self.subTest(action=action):
                with self.assertRaisesRegex(ValueError, "未知操作"):
                    self.state.action(action, {})

    def test_new_goal_invalidates_old_path(self):
        self.ready()
        self.state.navigation.update(path=[[0, 0, 0], [8, 8, 0]], stamp=time.time())
        self.state.action("nav_goal", dict(x=2, y=3, z=0, yaw=0))
        self.assertEqual(self.state.navigation["path"], [])
        self.assertEqual(self.state.navigation["stamp"], 0)
        with self.assertRaises(ValueError):
            self.state.action("nav_execute", {})

    def test_keep_archives_pending_without_honoring_a_display_name(self):
        pending = self.maps / ".workbench/pending/session/scans.pcd"
        pending.parent.mkdir(parents=True)
        pending.write_text("fixture")
        self.state.pending = str(pending.relative_to(self.maps))
        self.state.mode = "pending"
        self.state.action("keep", {"name": "friendly-name"})
        self.assertTrue((self.maps / "fastlio_session/scans.pcd").exists())
        self.assertFalse((self.maps / "friendly-name").exists())
        self.assertEqual(self.state.mode, "idle")

    def test_package_bounds_match_the_ui(self):
        for resolution, radius in ((.05, .55), (.6, .55), (.3, .1), (.3, 1.6)):
            with self.subTest(resolution=resolution, radius=radius):
                with self.assertRaises(ValueError):
                    self.state.action("package", dict(
                        file="sample.pcd", resolution=resolution, radius=radius))
        with patch.object(wb.threading, "Thread") as thread:
            self.state.action("package", dict(
                file="sample.pcd", resolution=.3, radius=.55))
            thread.return_value.start.assert_called_once()
            self.assertEqual(self.state.mode, "processing")

    def test_level_requires_candidates_for_the_same_file_revision(self):
        with self.assertRaises(ValueError):
            self.state.action("level", {"file": "sample.pcd", "candidate": 0})
        source = self.maps / "sample.pcd"
        self.state.ground = dict(
            key=(str(source), source.stat().st_mtime_ns-1), candidates=[{}])
        with self.assertRaises(ValueError):
            self.state.action("level", {"file": "sample.pcd", "candidate": 0})

    def test_initial_pose_requires_live_odometry(self):
        self.state.mode = "localizing"
        with self.assertRaises(ValueError):
            self.state.action("initialpose", {})
        self.state.telemetry.update(pose={"position": [0, 0, 0]},
                                    odom_stamp=time.time())
        self.state.action("initialpose", dict(x=1, y=2, z=.1, yaw=90))
        self.assertEqual(self.state.initial_pose_request, [1, 2, .1, 90])
        self.assertFalse(self.state.localization["accepted"])


if __name__ == "__main__":
    unittest.main()
