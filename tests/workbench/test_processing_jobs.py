"""地图处理取消测试：只启动无 ROS 的 Python 测试进程。"""
import subprocess
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

from workbench.runtime.processing import ProcessingJobs
from workbench.api.server import WorkbenchServer


class ProcessingJobsTests(unittest.TestCase):
    def test_worker_returns_business_error(self):
        with tempfile.TemporaryDirectory() as directory:
            result = ProcessingJobs().run(Path(directory), 'process', {'project': 'missing'})
        self.assertFalse(result['ok'])
        self.assertIn('找不到', result['error'])

    def test_cancel_running_job_and_reject_concurrent_job(self):
        jobs = ProcessingJobs()
        popen = subprocess.Popen
        started = threading.Event()
        processes = []
        def spawn(*args, **kwargs):
            proc = popen([sys.executable, '-c', 'import time; time.sleep(60)'], **kwargs)
            processes.append(proc)
            started.set()
            return proc
        results = []
        with patch('workbench.runtime.processing.subprocess.Popen', side_effect=spawn):
            thread = threading.Thread(target=lambda: results.append(jobs.run('.', 'process', {})))
            thread.start()
            self.assertTrue(started.wait(5))
            # run() 释放锁后才能观察到完整的进程句柄。
            self.assertFalse(jobs.run('.', 'level', {})['ok'])
            jobs.cancel()
            thread.join(5)
            self.assertFalse(thread.is_alive())
        self.assertFalse(results[0]['ok'])
        self.assertIn('中止', results[0]['error'])
        self.assertIsNotNone(processes[0].poll())

    def test_failed_preprocessing_keeps_previous_artifact(self):
        from workbench.maps.project import ProjectStore
        from workbench.tasks.preprocess import PreprocessTask
        with tempfile.TemporaryDirectory() as directory:
            project = ProjectStore(Path(directory)).create('大厅')
            (project.raw_dir / 'scans.pcd').write_text('raw')
            target = project.prepared_dir / 'prepared.pcd'
            target.write_text('previous-complete-cloud')

            def interrupted(command, **kwargs):
                staging = Path(command[command.index('--output-dir') + 1])
                (staging / 'localization.pcd').write_text('partial')
                raise subprocess.TimeoutExpired(command, 1)

            with patch('workbench.tasks.preprocess.subprocess.run', side_effect=interrupted):
                self.assertFalse(PreprocessTask(None).run(project).ok)
            self.assertEqual(target.read_text(), 'previous-complete-cloud')
            self.assertEqual(list(project.prepared_dir.iterdir()), [target])

    def test_project_summary_has_stable_folder(self):
        from workbench.maps.project import ProjectStore
        with tempfile.TemporaryDirectory() as directory:
            project = ProjectStore(Path(directory)).create('大厅')
            self.assertEqual(project.summary()['folder'], project.root.name)
            self.assertEqual(project.summary()['name'], '大厅')

    def test_abort_endpoint_keeps_projects(self):
        from unittest.mock import Mock
        api = Mock()
        server = WorkbenchServer(api)
        response = server.handle_post('/api/action', b'{"action":"abort_processing"}')
        self.assertTrue(response.payload['ok'])
        api.dispatch.assert_not_called()
