import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock

from scripts.process_manager import ProcessManager, ProcessError
from workbench.runtime.process import ProcessRuntime


class OwnedProcessStopTests(unittest.TestCase):
    def test_failed_stop_keeps_handle_for_retry(self):
        with tempfile.TemporaryDirectory() as directory:
            manager = ProcessManager(cwd=Path(directory), log_dir=Path(directory))
            process = Mock()
            process.stop.side_effect = ProcessError('group still alive')
            manager._procs['broken'] = process
            with self.assertRaises(ProcessError):
                manager.stop('broken')
            self.assertIs(manager.get('broken'), process)
            process.stop.side_effect = None
            manager.stop('broken')
            self.assertIsNone(manager.get('broken'))

    def test_dead_leader_with_live_children_is_still_owned_and_stoppable(self):
        runtime = ProcessRuntime.__new__(ProcessRuntime)
        runtime._declared_ports = {}
        process = Mock()
        process.alive.return_value = False
        process.group_members.return_value = [12345]
        runtime._manager = Mock()
        runtime._manager.get.return_value = process
        self.assertTrue(runtime.running('nav'))
        runtime.stop('nav')
        runtime._manager.stop.assert_called_once_with('nav', expect_ports=())
