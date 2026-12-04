"""安全审计回归：不启动 ROS 或实际进程。"""
import unittest
from unittest.mock import Mock

from workbench.runtime.process import ProcessRuntime
from workbench.tasks.base import TaskContext
from workbench.tasks.navigate import NavigateTask
from workbench.api.server import WorkbenchServer, MAX_BODY


class LifecycleAuditTests(unittest.TestCase):
    def test_stop_does_not_reap_external_processes(self):
        runtime = ProcessRuntime.__new__(ProcessRuntime)
        runtime._manager = Mock()
        runtime._manager.get.return_value = None
        runtime._declared_ports = {}
        runtime._reap_external = Mock()
        self.assertEqual(runtime.stop('fastlio'), [])
        runtime._reap_external.assert_not_called()

    def test_dead_navigation_cannot_execute(self):
        runtime = Mock()
        runtime.running.return_value = False
        ros = Mock()
        task = NavigateTask(TaskContext(runtime=runtime, ros=ros))
        task._active = True
        task._goal = {'x': 1}
        result = task.execute({'localization': {'accepted': True, 'fitness': 1},
                               'path': {'count': 3, 'fresh': True, 'age': 0}})
        self.assertFalse(result.ok)
        ros.publish_action.assert_not_called()

    def test_stop_publish_failure_is_not_success(self):
        ros = Mock()
        ros.publish_stop.return_value = False
        task = NavigateTask(TaskContext(runtime=Mock(), ros=ros))
        task._active = True
        self.assertFalse(task.stop().ok)
        self.assertTrue(task._stopped)

    def test_oversize_body_rejected(self):
        api = Mock()
        server = WorkbenchServer(api)
        self.assertEqual(server.handle_post('/api/action', b' ' * (MAX_BODY + 1)).status, 400)
        api.dispatch.assert_not_called()
