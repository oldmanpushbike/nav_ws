"""No robot/ROS: session recovery and shutdown use fake runtime/telemetry."""
import threading
import time
import unittest
from unittest.mock import Mock, patch

from tests.workbench.test_api import build, FakeRos


class SessionLifecycleTests(unittest.TestCase):
    def setUp(self):
        self.ros = FakeRos(snapshot={
            'localization': {'accepted': True, 'fitness': .95},
            'controller': {'mode': 'idle', 'vx': 0, 'wz': 0, 'fresh': True},
            'command_bridge': {'enabled': False, 'fresh': True},
        })
        self.api, self.store, self.project, self.tmp = build(with_pcd=True, ros=self.ros)
        self.runtime = self.api.context.runtime
        self.port_patch = patch('workbench.api.routes._port_health', return_value={})
        self.port_patch.start()
        self.release = threading.Event()

    def tearDown(self):
        self.release.set()
        thread = self.api.lifecycle._thread
        if thread:
            thread.join(3)
        self.port_patch.stop()
        self.tmp.cleanup()

    def start(self):
        response = self.api.dispatch('localize', {'project': self.project.root.name,
                                    'manual_pose': {'x': 1, 'y': 2, 'yaw': .3}})
        self.assertEqual(response.status, 200, response.payload)
        self.runtime.spawn = Mock(wraps=self.runtime.spawn)
        response = self.api.dispatch('start_nav', {'project': self.project.root.name})
        self.assertEqual(response.status, 200, response.payload)
        args = self.runtime.spawn.call_args.args[1]
        self.assertIn('package_path:=' + str(self.project.bundle_dir / 'navigation'), args)
        self.assertIn('radius:=0.42', args)
        self.assertEqual(response.payload['robot_radius'], 0.42)
        self.assertEqual(self.api.status().payload['session']['navigation']['robot_radius'], 0.42)

    def join_shutdown(self):
        self.api.lifecycle._thread.join(3)
        self.assertFalse(self.api.lifecycle._thread.is_alive())
        return self.api.status().payload['session']['shutdown']

    def test_snapshot_recovers_project_goal_path_and_execution_without_posts(self):
        self.start()
        self.api.dispatch('nav_goal', {'x': 3, 'y': 4, 'z': .4})
        self.ros._snapshot['path'] = {'count': 2, 'fresh': True, 'age': .1,
                                     'last_point': [3, 4, .4], 'points': [[1, 2, .4], [3, 4, .4]],
                                     'frame_id': 'map'}
        before = len(self.runtime.spawned)
        first = self.api.status().payload['session']
        second = self.api.status().payload['session']
        self.assertEqual(len(self.runtime.spawned), before)
        self.assertEqual(first['project']['folder'], self.project.root.name)
        self.assertEqual(first['navigation']['goal']['x'], 3)
        self.assertTrue(first['navigation']['readiness']['ready'])
        self.assertGreater(second['snapshot_sequence'], first['snapshot_sequence'])
        self.assertEqual(second['server_id'], first['server_id'])
        self.assertEqual(self.api.dispatch('nav_execute', {}).status, 200)
        self.assertEqual(self.api.status().payload['session']['navigation']['execution_state'], 'requested')

    def test_shutdown_is_ordered_idempotent_and_preserves_web_backend(self):
        self.start()
        response = self.api.dispatch('shutdown_navigation', {})
        self.assertEqual(response.status, 200)
        operation_id = response.payload['operation']['operation_id']
        operation = self.join_shutdown()
        self.assertEqual(operation['state'], 'completed')
        self.assertEqual(operation['remaining'], [])
        self.assertFalse(operation['motion_stop']['physical_stop_confirmed'])
        self.assertTrue(operation['motion_stop']['bridge_disabled'])
        positions = {name: self.runtime.stopped.index(name) for name in
                     ('nav', 'localization', 'fastlio', 'livox', 'rosbridge')}
        self.assertLess(positions['nav'], positions['localization'])
        self.assertLess(positions['localization'], positions['fastlio'])
        self.assertLess(positions['fastlio'], positions['livox'])
        self.assertLess(positions['livox'], positions['rosbridge'])
        self.assertNotIn('workbench', self.runtime.stopped)
        self.assertEqual(self.api.dispatch('shutdown_navigation', {}).payload['operation']['operation_id'], operation_id)
        self.assertFalse(self.api.navigate.active)
        self.assertFalse(self.api.localize.active)
        self.assertIsNone(self.api.navigate.goal)
        self.assertTrue(self.project.root.is_dir())

    def test_shutdown_does_not_queue_new_start_or_create_duplicate_worker(self):
        self.start()
        original_stop = self.runtime.stop
        entered = threading.Event()
        def slow_stop(*names):
            if 'nav' in names:
                entered.set()
                self.release.wait(3)
            return original_stop(*names)
        self.runtime.stop = slow_stop
        first = self.api.dispatch('shutdown_navigation', {})
        self.assertTrue(entered.wait(2))
        started = time.monotonic()
        self.assertEqual(self.api.dispatch('start_nav', {'project': self.project.root.name}).status, 400)
        self.assertLess(time.monotonic() - started, .5)
        second = self.api.dispatch('shutdown_navigation', {})
        self.assertEqual(first.payload['operation']['operation_id'], second.payload['operation']['operation_id'])
        # GET remains responsive while a process is stopping.
        self.assertEqual(self.api.status().payload['session']['shutdown']['state'], 'stopping')
        self.release.set()
        self.assertEqual(self.join_shutdown()['state'], 'completed')

    def test_failed_shutdown_reports_residual_and_can_retry(self):
        self.start()
        original_stop = self.runtime.stop
        def fail_nav(*names):
            if 'nav' in names:
                return ['nav: still running']
            return original_stop(*names)
        self.runtime.stop = fail_nav
        self.api.dispatch('shutdown_navigation', {})
        failed = self.join_shutdown()
        self.assertEqual(failed['state'], 'failed')
        self.assertIn('nav', failed['remaining'])
        self.assertTrue(self.api.navigate.active)
        self.runtime.stop = original_stop
        self.api.dispatch('shutdown_navigation', {})
        self.assertEqual(self.join_shutdown()['state'], 'completed')

    def test_crash_is_not_reported_as_ready_and_unknown_controller_blocks_execute(self):
        self.start()
        self.ros._snapshot['controller'] = {'mode': 'track', 'fresh': False}
        session = self.api.status().payload['session']
        self.assertEqual(session['navigation']['execution_state'], 'unknown')
        self.assertFalse(session['navigation']['readiness']['ready'])
        self.runtime._running.discard('nav')
        self.assertEqual(self.api.status().payload['session']['navigation']['state'], 'failed')

    def test_mapping_and_cross_project_navigation_are_rejected(self):
        self.start()
        self.assertEqual(self.api.dispatch('start', {}).status, 400)
        self.assertEqual(self.api.dispatch('stop_localization', {}).status, 400)
        other = self.store.create('other')
        (other.bundle_dir / 'localization.pcd').write_bytes(b'x')
        other.mark_stage('bundle')
        self.assertEqual(self.api.dispatch('start_nav', {'project': other.root.name}).status, 400)

    def test_execute_is_idempotent_and_rejects_stale_confirmation(self):
        self.start()
        self.api.dispatch('nav_goal', {'x': 3, 'y': 4})
        self.ros._snapshot['path'] = {'count': 2, 'fresh': True, 'age': 0, 'last_point': [3, 4, 0]}
        token = {'server_id': self.api.lifecycle.server_id, 'run_id': self.api.navigate.run_id,
                 'goal_revision': self.api.navigate._goal_revision}
        self.assertEqual(self.api.dispatch('nav_execute', token).status, 200)
        self.assertEqual(self.api.dispatch('nav_execute', token).status, 200)
        self.assertEqual(self.ros.actions.count('nav_execute'), 1)
        self.api.dispatch('nav_goal', {'x': 5, 'y': 6})
        self.ros._snapshot['path']['last_point'] = [5, 6, 0]
        self.assertEqual(self.api.dispatch('nav_execute', token).status, 400)
        self.assertEqual(self.ros.actions.count('nav_execute'), 1)

    def test_server_exit_rejects_new_commands(self):
        self.api.lifecycle.server_closing = True
        response = self.api.dispatch('start_nav', {'project': self.project.root.name})
        self.assertEqual(response.status, 400)
        self.assertIn('正在退出', response.payload['error'])
        self.assertEqual(self.runtime.spawned, [])

    def test_new_goal_must_match_path_endpoint(self):
        self.start()
        self.api.dispatch('nav_goal', {'x': 3, 'y': 4})
        self.ros._snapshot['path'] = {'count': 2, 'fresh': True, 'age': 0, 'last_point': [30, 40, 0]}
        readiness = self.api.status().payload['readiness']
        self.assertFalse(readiness['ready'])
        self.assertTrue(any('当前目标' in reason for reason in readiness['reasons']))
