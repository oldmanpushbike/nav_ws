"""回归：结束录制不能把上一轮的 scans.pcd 当成新图。"""
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from workbench.maps.project import ProjectStore
from workbench.tasks.base import TaskContext, TaskResult
from workbench.tasks.mapping import MappingTask
from tests.workbench.test_tasks import FakeRuntime, make_context


class MappingArchiveTests(unittest.TestCase):
    def test_recording_explicitly_enables_complete_map_save(self):
        runtime = FakeRuntime()
        task = MappingTask(make_context(runtime=runtime))
        self.assertTrue(task.start().ok)
        args = next(args for name, args, _ in runtime.spawned if name == 'fastlio')
        self.assertIn('pcd_save.pcd_save_en:=true', args)
        self.assertIn('pcd_save.interval:=-1', args)

    def test_unchanged_old_map_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scans = root / 'scans.pcd'
            scans.write_bytes(b'OLD MAP')
            stack = Mock()
            stack.start.return_value = TaskResult.success()
            stack.stop.return_value = []
            store = ProjectStore(root / 'maps')
            with patch('workbench.tasks.mapping._RAW_SCANS', scans):
                task = MappingTask(TaskContext(runtime=Mock()), stack=stack)
                self.assertTrue(task.start().ok)
                result = task.finish(store, 'new')
            self.assertFalse(result.ok)
            self.assertIn('不是本次', result.message)
            self.assertEqual(store.list(), [])

    def test_map_is_read_only_after_exit_has_written_it(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            scans = root / 'scans.pcd'
            scans.write_bytes(b'OLD MAP')
            os.utime(scans, (100, 100))
            stack = Mock()
            stack.start.return_value = TaskResult.success()
            def flush_on_exit():
                scans.write_bytes(b'NEW COMPLETE MAP')
                os.utime(scans, (200, 200))
                return []
            stack.stop.side_effect = flush_on_exit
            store = ProjectStore(root / 'maps')
            with patch('workbench.tasks.mapping._RAW_SCANS', scans):
                task = MappingTask(TaskContext(runtime=Mock()), stack=stack)
                task.start()
                result = task.finish(store, 'new')
            self.assertTrue(result.ok, result.message)
            self.assertEqual(Path(result.data['file']).read_bytes(), b'NEW COMPLETE MAP')
            stack.stop.assert_called_once()

    def test_stop_failure_does_not_archive_old_data(self):
        stack = Mock()
        stack.stop.return_value = ['fastlio: still running']
        store = Mock()
        result = MappingTask(TaskContext(runtime=Mock()), stack=stack).finish(store, 'new')
        self.assertFalse(result.ok)
        store.create.assert_not_called()
