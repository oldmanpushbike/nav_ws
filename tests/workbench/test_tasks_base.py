"""任务基类的测试。用假 runtime，不启动任何进程。"""

from __future__ import annotations

import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.tasks.base import Task, TaskContext, TaskError, TaskResult


class FakeRuntime:
    """记录调用，模拟成功/失败。"""

    def __init__(self, running: set[str] | None = None, release_fail: list[str] | None = None):
        self.spawned: list[tuple[str, list[str], tuple[int, ...]]] = []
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
                held.append(f"{name}: 端口仍占用")
        return held

    def running(self, name):
        return name in self._running

    def snapshot(self):
        return {"processes": {n: {"running": True} for n in self._running}}

    def ros_ready(self):
        return bool(self._running)


class DummyTask(Task):
    process_names = ("alpha", "beta")

    def __init__(self, context, *, fail: str | None = None):
        super().__init__(context)
        self._fail = fail
        self.start_count = 0

    def _start(self, **kwargs):
        self.start_count += 1
        if self._fail:
            raise TaskError(self._fail)
        self.context.runtime.spawn("alpha", ["run", "alpha"])
        return TaskResult.success("已启动")


class TaskLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.runtime = FakeRuntime()
        self.events = []
        self.ctx = TaskContext(
            runtime=self.runtime,
            emit=lambda event, payload: self.events.append((event, payload)),
        )

    def test_start_marks_active(self):
        task = DummyTask(self.ctx)
        result = task.start()
        self.assertTrue(result.ok)
        self.assertTrue(task.active)
        self.assertEqual(self.runtime.spawned[0][0], "alpha")

    def test_double_start_is_rejected(self):
        task = DummyTask(self.ctx)
        task.start()
        second = task.start()
        self.assertFalse(second.ok)
        self.assertIn("已在进行中", second.message)
        self.assertEqual(task.start_count, 1)

    def test_start_error_keeps_inactive(self):
        task = DummyTask(self.ctx, fail="传感器未就绪")
        result = task.start()
        self.assertFalse(result.ok)
        self.assertFalse(task.active)
        self.assertEqual(task.last_error, "传感器未就绪")

    def test_stop_stops_all_declared_processes(self):
        task = DummyTask(self.ctx)
        task.start()
        result = task.stop()
        self.assertTrue(result.ok)
        self.assertFalse(task.active)
        self.assertEqual(sorted(self.runtime.stopped), ["alpha", "beta"])

    def test_stop_reports_unreleased_ports(self):
        runtime = FakeRuntime(release_fail=["alpha"])
        task = DummyTask(TaskContext(runtime=runtime))
        task.start()
        result = task.stop()
        self.assertIn("端口仍被占用", result.message)

    def test_status_reports_process_health(self):
        task = DummyTask(self.ctx)
        self.assertEqual(task.status()["processes_alive"], False)
        task.start()
        status = task.status()
        self.assertTrue(status["active"])
        self.assertTrue(status["processes_alive"])
        self.assertIsNotNone(status["started_at"])

    def test_events_emitted(self):
        task = DummyTask(self.ctx)
        task.start()
        task.stop()
        kinds = [e for e, _ in self.events]
        self.assertIn("task_started", kinds)
        self.assertIn("task_stopped", kinds)


class TaskResultTests(unittest.TestCase):
    def test_success_payload(self):
        result = TaskResult.success("ok", count=3)
        self.assertEqual(result.to_dict(), {"ok": True, "message": "ok", "count": 3})

    def test_failure_without_message(self):
        result = TaskResult.failure("")
        self.assertFalse(result.ok)
        self.assertEqual(result.to_dict(), {"ok": False})


if __name__ == "__main__":
    unittest.main()
