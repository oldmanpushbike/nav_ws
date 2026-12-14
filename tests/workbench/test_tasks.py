"""任务层测试。用假 runtime / 假 ROS，不启动任何进程或话题。"""

from __future__ import annotations

import sys
import tempfile
import unittest
from datetime import datetime, timedelta
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.maps.project import ProjectStore
from workbench.tasks.base import TaskContext, TaskResult
from workbench.tasks.mapping import LocalizeTask, MappingTask, SensorStack, _resolve_pose
from workbench.tasks.navigate import MIN_FITNESS, NavigateTask, SpeedLimitTask
from workbench.tasks.preprocess import PreprocessTask


class FakeRuntime:
    def __init__(self, running=None, release_fail=None):
        self.spawned: list[tuple[str, list, tuple]] = []
        self.stopped: list[str] = []
        self._running = set(running or ())
        self._release_fail = release_fail or []

    def spawn(self, name, args, *, ports=()):
        self.spawned.append((name, list(args), tuple(ports)))
        self._running.add(name)

    def stop(self, *names):
        held = []
        for name in names:
            self.stopped.append(name)
            self._running.discard(name)
            if name in self._release_fail:
                held.append(f"{name}: port busy")
        return held

    def running(self, name):
        return name in self._running

    def snapshot(self):
        return {"processes": {n: {"running": True} for n in self._running}}

    def ros_ready(self):
        return bool(self._running)


class FakeRos:
    def __init__(self, snapshot=None, publish_ok=True):
        self._snapshot = snapshot or {}
        self.publish_ok = publish_ok
        self.goals: list[tuple] = []
        self.actions: list[str] = []
        self.stops = 0
        self.speed_limits: list[float] = []

    def snapshot(self):
        return self._snapshot

    def publish_goal(self, x, y, z, yaw=0.0, frame_id="map"):
        self.goals.append((x, y, z, yaw, frame_id))
        return self.publish_ok

    def publish_initial_pose(self, x, y, z, yaw=0.0, frame_id="map"):
        return self.publish_ok

    def publish_stop(self):
        self.stops += 1
        return self.publish_ok

    def publish_action(self, action, payload=None):
        self.actions.append(action)
        return self.publish_ok

    def publish_speed_limit(self, limit):
        self.speed_limits.append(limit)
        return self.publish_ok


def make_context(runtime=None, ros=None, now=None):
    clock = (lambda: now) if isinstance(now, datetime) else datetime.now
    return TaskContext(runtime=runtime or FakeRuntime(), ros=ros or FakeRos(),
                       clock=clock)


class PreprocessGuardTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_rejects_legacy_project(self):
        legacy = self.root / "bundle_20260101_000000_000000"
        legacy.mkdir()
        project = self.store.get(legacy.name)
        task = PreprocessTask(make_context())
        self.assertFalse(task.run(project).ok)

    def test_rejects_missing_raw_data(self):
        project = self.store.create("空项目")
        task = PreprocessTask(make_context())
        result = task.run(project)
        self.assertFalse(result.ok)
        self.assertIn("01_raw", result.message)

    def test_rejects_out_of_range_voxel(self):
        project = self.store.create("项目")
        (project.raw_dir / "scans.pcd").write_bytes(b"x")
        task = PreprocessTask(make_context())
        self.assertFalse(task.run(project, voxel=5.0).ok)
        self.assertFalse(task.run(project, voxel=0.001).ok)

    def test_rejects_missing_source_file(self):
        project = self.store.create("项目")
        task = PreprocessTask(make_context())
        result = task.run(project, source="不存在.pcd")
        self.assertFalse(result.ok)


class MappingTaskTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_start_spawns_sensors(self):
        runtime = FakeRuntime()
        task = MappingTask(make_context(runtime=runtime))
        self.assertTrue(task.start().ok)
        names = [n for n, _, _ in runtime.spawned]
        self.assertIn("livox", names)
        self.assertIn("fastlio", names)

    def test_refuses_when_sensors_already_running(self):
        runtime = FakeRuntime(running={"fastlio"})
        task = MappingTask(make_context(runtime=runtime))
        self.assertFalse(task.start().ok)

    def test_finish_requires_name(self):
        task = MappingTask(make_context())
        result = task.finish(self.store, "   ")
        self.assertFalse(result.ok)
        self.assertIn("名字", result.message)


class SensorStackTests(unittest.TestCase):
    """传感器启动后必须验证 LIO 真的在跑，不能 spawn 成功就返回。"""

    def _stack(self, runtime):
        return SensorStack(make_context(runtime=runtime))

    def test_fails_when_lio_exits_immediately(self):
        class DyingRuntime(FakeRuntime):
            """spawn 成功但进程立刻不在。"""

            def spawn(self, name, args, *, ports=()):
                self.spawned.append((name, list(args), tuple(ports)))

            def ros_ready(self):
                return False

        runtime = DyingRuntime()
        result = self._stack(runtime).start(warmup=0.2)
        self.assertFalse(result.ok)
        self.assertIn("启动失败", result.message)

    def test_returns_without_waiting_for_ros(self):
        """启动改为异步：拉起进程就返回，不等 ROS 就绪。

        原来同步等 8 秒，前端点「开始建图」后请求一直挂着，界面像卡死。
        """
        runtime = FakeRuntime()

        def slow_ready():
            return False                     # 永远不就绪

        runtime.ros_ready = slow_ready
        import time as _t
        start = _t.monotonic()
        result = self._stack(runtime).start()
        elapsed = _t.monotonic() - start

        self.assertTrue(result.ok, result.message)
        self.assertLess(elapsed, 3.0, f"启动耗时 {elapsed:.1f}s，应小于 3s")

    def test_succeeds_when_ready(self):
        runtime = FakeRuntime()
        result = self._stack(runtime).start(warmup=1.0)
        self.assertTrue(result.ok)

    def test_refuses_when_already_running(self):
        runtime = FakeRuntime(running={"fastlio"})
        self.assertFalse(self._stack(runtime).start(warmup=0.2).ok)


class MappingFinishStopsSensorsTests(unittest.TestCase):
    """结束建图必须停掉 LIO 与雷达，否则下次建图会报「已在运行」。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.store = ProjectStore(Path(self.tmp.name))

    def tearDown(self):
        self.tmp.cleanup()

    def _task(self, runtime):
        return MappingTask(make_context(runtime=runtime))

    def test_stops_sensors_even_when_finish_fails(self):
        """没命名就直接返回失败，但传感器仍要被停掉。"""
        runtime = FakeRuntime(running={"livox", "fastlio"})
        task = self._task(runtime)
        task._active = True

        result = task.finish(self.store, "   ")
        self.assertFalse(result.ok)
        self.assertIn("fastlio", runtime.stopped)
        self.assertIn("livox", runtime.stopped)
        self.assertFalse(task.active)

    def test_stops_sensors_when_pcd_missing(self):
        from workbench.tasks import mapping as mapping_mod

        with tempfile.TemporaryDirectory() as tmp:
            missing = Path(tmp) / "不存在.pcd"
            original = mapping_mod._RAW_SCANS
            mapping_mod._RAW_SCANS = missing
            try:
                runtime = FakeRuntime(running={"livox", "fastlio"})
                task = self._task(runtime)
                task._active = True

                result = task.finish(self.store, "门厅")
                self.assertFalse(result.ok)
                self.assertIn("fastlio", runtime.stopped)
                self.assertIn("livox", runtime.stopped)
            finally:
                mapping_mod._RAW_SCANS = original

    def test_success_also_stops_sensors(self):
        import time
        from workbench.tasks import mapping as mapping_mod

        # 伪造一个本次产生的 scans.pcd
        with tempfile.TemporaryDirectory() as tmp:
            fake = Path(tmp) / "scans.pcd"
            fake.write_bytes(b"# .PCD v0.7\nDATA ascii\n0 0 0\n")
            original = mapping_mod._RAW_SCANS
            mapping_mod._RAW_SCANS = fake
            try:
                runtime = FakeRuntime(running={"livox", "fastlio"})
                task = self._task(runtime)
                task._active = True
                task._started_mtime = fake.stat().st_mtime - 1

                result = task.finish(self.store, "门厅")
                self.assertTrue(result.ok, result.message)
                self.assertIn("fastlio", runtime.stopped)
                self.assertIn("livox", runtime.stopped)
            finally:
                mapping_mod._RAW_SCANS = original


class LocalizeGuardTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_requires_project(self):
        task = LocalizeTask(make_context())
        self.assertFalse(task.start().ok)

    def test_rejects_project_without_pcd(self):
        project = self.store.create("空项目")
        task = LocalizeTask(make_context())
        result = task.start(project=project)
        self.assertFalse(result.ok)
        self.assertIn("PCD", result.message)

    def test_rejects_unknown_backend(self):
        project = self.store.create("项目")
        (project.bundle_dir / "localization.pcd").write_bytes(b"x")
        task = LocalizeTask(make_context())
        self.assertFalse(task.start(project=project, backend="magic").ok)

    def test_refine_requires_accepted_localization(self):
        project = self.store.create("项目")
        (project.bundle_dir / "localization.pcd").write_bytes(b"x")
        task = LocalizeTask(make_context())
        result = task.refine_pose(project, "hall", {"accepted": False})
        self.assertFalse(result.ok)
        self.assertIn("未通过匹配", result.message)

    def test_refine_writes_pose_and_radar_height(self):
        project = self.store.create("项目")
        (project.bundle_dir / "localization.pcd").write_bytes(b"x")
        pose = project.poses_store().add("门厅", x=5.0, y=2.0)

        class FakeSampler:
            def radar_height_for(self, x, y, z):
                return 0.36

        task = LocalizeTask(make_context(ros=FakeRos(snapshot={"odometry": {
            "x": 0.5, "y": 0.0, "z": 0.02, "yaw": 1.57,
            "roll": 0.0, "pitch": 0.0, "fresh": True,
        }})))
        result = task.refine_pose(project, pose.id, {
            "accepted": True,
            "fitness": 0.93,
            "transform": [[1, 0, 0, 3.0], [0, 1, 0, -1.3], [0, 0, 1, 0.42], [0, 0, 0, 1]],
            "yaw": 1.57,
            "_ground_sampler": FakeSampler(),
        })
        self.assertTrue(result.ok)
        refreshed = project.poses_store().get(pose.id)
        self.assertAlmostEqual(refreshed.x, 3.5)
        self.assertAlmostEqual(refreshed.z, 0.44)
        self.assertAlmostEqual(refreshed.yaw, 1.57)
        self.assertEqual(refreshed.source, "refined")
        self.assertAlmostEqual(project.radar_height, 0.36)
        self.assertEqual(project.radar_height_source, "refined")


class ResolvePoseTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)
        self.project = self.store.create("项目")
        (self.project.bundle_dir / "localization.pcd").write_bytes(b"x")

    def tearDown(self):
        self.tmp.cleanup()

    def test_unknown_pose(self):
        self.assertFalse(_resolve_pose(self.project, "nope", None).ok)

    def test_pose_without_z_requires_sampler(self):
        pose = self.project.poses_store().add("门厅", x=1, y=2)
        result = _resolve_pose(self.project, pose.id, None)
        self.assertFalse(result.ok)
        self.assertIn("精化", result.message)

    def test_pose_without_z_uses_sampler(self):
        pose = self.project.poses_store().add("门厅", x=1, y=2)

        class FakeSampler:
            def resolve_z(self, x, y, radar_height):
                return 0.42

        result = _resolve_pose(self.project, pose.id, FakeSampler())
        self.assertTrue(result.ok)
        self.assertAlmostEqual(result.data["pose"]["z"], 0.42)

    def test_refined_pose_uses_stored_z(self):
        pose = self.project.poses_store().add("门厅", x=1, y=2)
        self.project.poses_store().refine(pose.id, x=1, y=2, z=0.44, yaw=0.1)
        result = _resolve_pose(self.project, pose.id, None)
        self.assertTrue(result.ok)
        self.assertAlmostEqual(result.data["pose"]["z"], 0.44)


class NavigateReadinessTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)
        self.project = self.store.create("项目")
        (self.project.bundle_dir / "localization.pcd").write_bytes(b"x")
        (self.project.bundle_dir / "bundle.json").write_text('{"robot_radius": 0.25}')
        nav = self.project.bundle_dir / "navigation"
        nav.mkdir()
        for name in ("meta.yaml", "octomap_msg.npz", "layers.npz"):
            (nav / name).touch()
        self.project.mark_stage("bundle")

    def tearDown(self):
        self.tmp.cleanup()

    def _status(self, accepted=True, fitness=0.9, count=10, age=1.0, fresh=True):
        return {
            "localization": {"accepted": accepted, "fitness": fitness},
            "path": {"count": count, "age": age, "fresh": fresh},
        }

    def test_requires_project_bundle(self):
        empty = self.store.create("未打包")
        task = NavigateTask(make_context())
        self.assertFalse(task.start(project=empty).ok)

    def test_missing_navigation_package_does_not_spawn(self):
        (self.project.bundle_dir / "navigation" / "meta.yaml").unlink()
        runtime = FakeRuntime()
        task = NavigateTask(make_context(runtime=runtime))
        self.assertIn("找不到完整的导航地图包", task.start(project=self.project).message)
        self.assertEqual(runtime.spawned, [])

    def test_invalid_navigation_radius_never_falls_back(self):
        manifest = self.project.bundle_dir / "bundle.json"
        manifest.unlink()
        for content in (None, '{}', '{"robot_radius": true}', '{"robot_radius": 0.1}',
                        '{"robot_radius": NaN}', '{"robot_radius": "0.25"}'):
            with self.subTest(content=content):
                if content is not None:
                    manifest.write_text(content)
                runtime = FakeRuntime()
                task = NavigateTask(make_context(runtime=runtime))
                self.assertIn("规划半径", task.start(project=self.project).message)
                self.assertEqual(runtime.spawned, [])

    def test_start_spawns_nav(self):
        runtime = FakeRuntime()
        task = NavigateTask(make_context(runtime=runtime))
        self.assertTrue(task.start(project=self.project).ok)
        self.assertEqual(runtime.spawned[0][0], "nav")

    def test_goal_before_start_rejected(self):
        task = NavigateTask(make_context())
        self.assertFalse(task.set_goal(1, 2, 0.3).ok)

    def test_goal_publishes(self):
        ros = FakeRos()
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"}), ros=ros))
        task.start(project=self.project)
        result = task.set_goal(3.0, -1.0, 0.4, 1.57)
        self.assertTrue(result.ok)
        self.assertEqual(ros.goals[0][:4], (3.0, -1.0, 0.4, 1.57))

    def test_not_ready_without_localization(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        state = task.readiness(self._status(accepted=False))
        self.assertFalse(state["ready"])
        self.assertTrue(any("定位" in r for r in state["reasons"]))

    def test_not_ready_with_low_fitness(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        state = task.readiness(self._status(fitness=MIN_FITNESS - 0.1))
        self.assertFalse(state["ready"])

    def test_not_ready_without_path(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        state = task.readiness(self._status(count=0))
        self.assertFalse(state["ready"])
        self.assertTrue(any("规划" in r for r in state["reasons"]))

    def test_not_ready_with_stale_path(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        state = task.readiness(self._status(age=120, fresh=False))
        self.assertFalse(state["ready"])
        self.assertTrue(any("过期" in r for r in state["reasons"]))

    def test_ready_when_all_conditions_met(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        state = task.readiness(self._status())
        self.assertTrue(state["ready"], state["reasons"])

    def test_shared_plan_lifecycle(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        def plan(status):
            return task.plan_status(status, nav_alive=True, closing=False)
        self.assertEqual(plan(self._status(count=0))["state"], "failed")
        self.assertIn("同一个栅格", plan(self._status(count=1))["reason"])
        waiting = self._status()
        waiting.pop("path")
        self.assertEqual(plan(waiting)["state"], "planning")
        self.assertEqual(plan(self._status(age=1))["state"], "ready")
        self.assertEqual(plan(self._status(age=4, fresh=False))["state"], "expired")
        self.assertTrue(plan(self._status(age=4, fresh=False))["preview"])
        task._goal_requested_at -= 20
        self.assertEqual(plan(self._status(count=0))["state"], "failed")
        self.assertFalse(task.readiness(self._status(age=1))["ready"], "late paths cannot execute")
        task.stop()
        self.assertEqual(plan(self._status(age=1))["state"], "cancelled")
        self.assertFalse(plan(self._status(age=1))["preview"])

    def test_path_must_match_goal_heading(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3, 1.2)
        status = self._status()
        status["path"].update(last_point=[1, 2, 0.3], last_yaw=0.0)
        self.assertFalse(task.readiness(status)["ready"])
        status["path"]["last_yaw"] = 1.2
        self.assertTrue(task.readiness(status)["ready"])

    def test_execute_blocked_when_not_ready(self):
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"})))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        result = task.execute(self._status(accepted=False))
        self.assertFalse(result.ok)
        self.assertIn("不能执行", result.message)

    def test_scan_reference_is_retained_but_local_readiness_is_independent(self):
        ros = FakeRos()
        ros.scan_drive = True
        ros.set_direct_drive = lambda direct: None
        ros.motion_blockers = lambda: []
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"}), ros=ros))
        self.assertTrue(task.start(project=self.project, controller_mode="unified_scan").ok)
        self.assertTrue(task.set_goal(1, 2, 0.3).ok)
        old = self._status(age=300, fresh=False)
        task._goal_requested_at -= 301
        self.assertEqual(task.plan_status(old, nav_alive=True, closing=False)["state"], "ready")
        self.assertTrue(task.readiness(old)["ready"])
        ros.motion_blockers = lambda: ["等待 SCAN 更新局部轨迹"]
        result = task.readiness(old)
        self.assertFalse(result["ready"])
        self.assertEqual(result["reasons"], ["等待 SCAN 更新局部轨迹"])
        self.assertEqual(task.plan_status(old, nav_alive=True, closing=False)["state"], "ready")

    def test_continuous_direct_opts_out_of_scan_without_low_speed_mode(self):
        ros = FakeRos()
        ros.scan_drive = True
        ros.motion_interface = "test0"
        modes = []
        ros.set_direct_drive = modes.append
        runtime = FakeRuntime(running={"fastlio"})
        task = NavigateTask(make_context(runtime=runtime, ros=ros))
        self.assertTrue(task.start(project=self.project, controller_mode="unified_direct").ok)
        self.assertEqual(modes, [True])
        self.assertEqual(task.controller_mode, "unified")
        self.assertIn("direct_drive:=true", runtime.spawned[0][1])
        self.assertIn("max_vx:=0.35", runtime.spawned[1][1])
        self.assertIn("start_enabled:=false", runtime.spawned[1][1])
        self.assertNotIn("motion_test:=true", runtime.spawned[0][1])

    def test_scan_preview_never_enables_motion(self):
        ros = FakeRos()
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"}), ros=ros))
        task.start(project=self.project, controller_mode="unified_scan")
        self.assertTrue(task.set_goal(1, 2, 0.3).ok)
        self.assertIn("仅供预览", task.execute(self._status()).message)
        self.assertNotIn("nav_execute", ros.actions)

    def test_execute_sends_action(self):
        ros = FakeRos()
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"}), ros=ros))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)
        self.assertTrue(task.execute(self._status()).ok)
        self.assertIn("nav_execute", ros.actions)

    def test_stop_requires_replan(self):
        ros = FakeRos()
        task = NavigateTask(make_context(runtime=FakeRuntime(running={"fastlio"}), ros=ros))
        task.start(project=self.project)
        task.set_goal(1, 2, 0.3)

        result = task.stop()
        self.assertTrue(result.ok)
        self.assertTrue(result.data["needs_replan"])
        self.assertEqual(ros.stops, 2)  # 启动栈先禁用运动，随后显式停止。

        state = task.readiness(self._status())
        self.assertFalse(state["ready"])
        self.assertTrue(any("停止" in r for r in state["reasons"]))

    def test_full_stop_terminates_nav(self):
        runtime = FakeRuntime(running={"fastlio"})
        task = NavigateTask(make_context(runtime=runtime))
        task.start(project=self.project)
        result = task.stop(full=True)
        self.assertTrue(result.ok)
        self.assertFalse(task.active)
        self.assertIn("nav", runtime.stopped)


class SpeedLimitTests(unittest.TestCase):
    def test_rejects_out_of_range(self):
        task = SpeedLimitTask(make_context())
        self.assertFalse(task.set(0.01).ok)
        self.assertFalse(task.set(5.0).ok)

    def test_publishes_valid_limit(self):
        ros = FakeRos()
        task = SpeedLimitTask(make_context(ros=ros))
        self.assertTrue(task.set(0.2).ok)
        self.assertEqual(ros.speed_limits, [0.2])


if __name__ == "__main__":
    unittest.main()
