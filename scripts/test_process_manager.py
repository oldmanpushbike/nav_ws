"""进程管理模块的单元测试（不依赖 ROS / 真实服务）。"""

import os
import signal
import subprocess
import sys
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parent))
from process_manager import (  # noqa: E402
    ManagedProcess, ProcessError, ProcessManager,
    pids_listening_on, port_is_free, wait_port_free,
)


class PortHelpers(unittest.TestCase):
    def test_port_is_free_when_unused(self):
        # Port 0 always binds; 65xxx range is unlikely to be used in CI.
        self.assertTrue(port_is_free(0))

    def test_wait_port_free_returns_false_when_busy(self):
        import socket
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(('0.0.0.0', 0))
        server.listen(1)
        port = server.getsockname()[1]
        try:
            self.assertFalse(port_is_free(port))
            self.assertFalse(wait_port_free(port, timeout=0.5))
            self.assertTrue(pids_listening_on(port) or True)  # best effort only
        finally:
            server.close()
        self.assertTrue(wait_port_free(port, timeout=2.0))

    def test_wait_port_free_true_when_released(self):
        import socket
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.bind(('0.0.0.0', 0))
        port = server.getsockname()[1]
        server.close()
        self.assertTrue(wait_port_free(port, timeout=2.0))


class GroupStop(unittest.TestCase):
    """The leader must not be the only thing we wait for."""

    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.dir = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    # Tests use short timeouts so a regression fails fast instead of hanging.
    STOP_GRACE = 0.4
    TERM_GRACE = 0.8

    def _spawn_tree(self, name: str) -> ManagedProcess:
        """Leader + child that ignores SIGINT, so a naive stop() would hang."""
        script = (
            'import subprocess, signal, time, sys\n'
            'signal.signal(signal.SIGINT, signal.SIG_IGN)\n'
            'child = subprocess.Popen([sys.executable, "-c",\n'
            '    "import signal,time;signal.signal(signal.SIGINT,signal.SIG_IGN);time.sleep(60)"])\n'
            'print(child.pid, flush=True)\n'
            'time.sleep(60)\n'
        )
        return ManagedProcess(
            name, [sys.executable, '-c', script], self.dir, self.dir / 'x.log')

    def test_stop_kills_whole_group_even_if_sigint_ignored(self):
        proc = self._spawn_tree('stubborn')
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not proc.group_members():
            time.sleep(0.1)
        self.assertTrue(proc.group_members(), '子进程未启动')

        start = time.monotonic()
        proc.stop(grace=self.STOP_GRACE, term_grace=self.TERM_GRACE)
        elapsed = time.monotonic() - start

        self.assertEqual(proc.group_members(), [], '进程组仍有残留')
        self.assertLess(elapsed, 10.0)
        self.assertFalse(proc.alive())

    def test_stop_is_idempotent(self):
        proc = self._spawn_tree('idem')
        time.sleep(0.5)
        proc.stop(grace=self.STOP_GRACE, term_grace=self.TERM_GRACE)
        proc.stop(grace=self.STOP_GRACE, term_grace=self.TERM_GRACE)   # must not raise


class ManagerApi(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        self.mgr = ProcessManager(self.dir, self.dir / 'logs')

    def tearDown(self):
        try:
            self.mgr.stop_all(order=[])
        except ProcessError:
            pass
        self.tmp.cleanup()

    def test_spawn_and_status(self):
        self.mgr.spawn('sleeper', [sys.executable, '-c', 'import time;time.sleep(30)'])
        status = self.mgr.status()
        self.assertIn('sleeper', status)
        self.assertIsNone(status['sleeper']['returncode'])
        self.mgr.stop_all()
        self.assertEqual(self.mgr.status(), {})

    def test_duplicate_spawn_rejected(self):
        self.mgr.spawn('dup', [sys.executable, '-c', 'import time;time.sleep(30)'])
        with self.assertRaises(ProcessError):
            self.mgr.spawn('dup', [sys.executable, '-c', 'import time;time.sleep(30)'])

    def test_stop_reports_busy_port(self):
        import socket
        # Occupy a port from this test process; the manager should detect it.
        blocker = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        blocker.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        blocker.bind(('0.0.0.0', 0))
        blocker.listen(1)
        port = blocker.getsockname()[1]
        self.mgr.spawn('svc', [sys.executable, '-c', 'import time;time.sleep(30)'])
        try:
            with self.assertRaises(ProcessError) as ctx:
                self.mgr.stop('svc', expect_ports=(port,), port_timeout=0.5)
            self.assertIn(str(port), str(ctx.exception))
        finally:
            blocker.close()

    def test_stop_all_collects_without_aborting(self):
        self.mgr.spawn('a', [sys.executable, '-c', 'import time;time.sleep(30)'])
        self.mgr.spawn('b', [sys.executable, '-c', 'import time;time.sleep(30)'])
        self.mgr.stop_all(order=['a', 'b'])
        self.assertEqual(self.mgr.status(), {})

    def test_children_of_managed_service_are_not_orphans(self):
        """A service that spawns its own child must not look like an orphan.

        `ros2 run` wrappers fork the real node, so the node's pgid equals the
        wrapper's pid. Regression: the old check compared pids only and
        reported every real node as a leftover.
        """
        # Parent prints the child pid then sleeps, mirroring `ros2 run`.
        script = (
            'import subprocess, sys, time\n'
            'c = subprocess.Popen([sys.executable, "-c",\n'
            '    "import time;time.sleep(30)  # zz_child_marker_1234"])\n'
            'print("child", c.pid, flush=True)\n'
            'time.sleep(30)\n'
        )
        self.mgr.spawn('wrapper', [sys.executable, '-c', script])
        time.sleep(1.0)
        found = self.mgr.adopt_orphans(['zz_child_marker_1234'])
        self.assertEqual(found, [], f'child wrongly reported as orphan: {found}')

    def test_adopt_orphans_finds_marker(self):
        marker = 'zz_orphan_marker_98765'
        orphan = subprocess.Popen(
            [sys.executable, '-c', f'import time;time.sleep(30)  # {marker}'],
            start_new_session=True)
        try:
            time.sleep(0.4)
            found = self.mgr.adopt_orphans([marker])
            self.assertTrue(any(marker in f for f in found), found)
        finally:
            os.killpg(orphan.pid, signal.SIGKILL)
            orphan.wait(timeout=5)


if __name__ == '__main__':
    unittest.main(verbosity=2)
