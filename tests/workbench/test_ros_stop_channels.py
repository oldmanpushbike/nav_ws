import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from workbench.runtime.ros import RosBridge


class RosStopChannelsTests(unittest.TestCase):
    def test_stop_sends_disable_zero_velocity_and_controller_action(self):
        bridge = RosBridge(autostart=False)
        bridge._node = object()
        bridge._action_pub = Mock()
        bridge._enable_pub = Mock()
        bridge._odom_pub = Mock()
        bridge._stop_pub = Mock()
        with patch('workbench.runtime.ros.Bool', create=True, side_effect=lambda **kw: SimpleNamespace(**kw)), \
             patch('workbench.runtime.ros.String', create=True, side_effect=SimpleNamespace), \
             patch('workbench.runtime.ros.Twist', create=True, side_effect=SimpleNamespace):
            self.assertTrue(bridge.publish_stop())
            action = json.loads(bridge._action_pub.publish.call_args.args[0].data)
            self.assertEqual(action['action'], 'nav_stop')
            self.assertFalse(bridge._enable_pub.publish.call_args.args[0].data)
            bridge._odom_pub.publish.assert_called_once()
            bridge._stop_pub.publish.assert_called_once()
            self.assertFalse(bridge.publish_action('nav_execute'))
            self.assertFalse(bridge._enable_pub.publish.call_args.args[0].data)

    def test_motion_ends_without_resending_enable(self):
        bridge = RosBridge(autostart=False, motion_interface='test0')
        bridge._node = object()
        bridge._action_pub = Mock()
        bridge._enable_pub = Mock()
        bridge._odom_pub = Mock()
        bridge._stop_pub = Mock()
        bridge._valid_pub = Mock()
        bridge.motion_blockers = Mock(return_value=[])
        bridge._motion_input_reasons = Mock(return_value=[])
        bridge._stamp = Mock(return_value=10.0)
        with patch('workbench.runtime.ros.Bool', create=True, side_effect=SimpleNamespace), \
             patch('workbench.runtime.ros.String', create=True, side_effect=SimpleNamespace), \
             patch('workbench.runtime.ros.Twist', create=True, side_effect=SimpleNamespace):
            self.assertTrue(bridge.publish_action('nav_execute'))
            self.assertFalse(bridge.publish_action('nav_execute'))
            bridge._motion_tick()
            bridge._stamp.return_value = 11.6
            bridge._motion_tick()
            bridge._motion_tick()
            self.assertEqual([c.args[0].data for c in bridge._enable_pub.publish.call_args_list], [True, False])
            self.assertFalse(bridge._valid_pub.publish.call_args.args[0].data)
            bridge._stop_pub.publish.assert_called_once()

    def test_continuous_scan_heartbeats_and_latches_a_cancelled_segment(self):
        bridge = RosBridge(autostart=False, motion_interface='test0', scan_drive=True)
        bridge._node = object()
        bridge._action_pub, bridge._enable_pub = Mock(), Mock()
        bridge._odom_pub, bridge._stop_pub, bridge._valid_pub, bridge._motion_heartbeat = (Mock() for _ in range(4))
        bridge.motion_blockers = Mock(return_value=[])
        bridge._motion_input_reasons = Mock(return_value=[])
        bridge._stamp = Mock(return_value=10.0)
        bridge.clear_path(goal_stamp_ns=1)
        header = SimpleNamespace(frame_id='map', stamp=SimpleNamespace(sec=2, nanosec=0))
        cancel = SimpleNamespace(source=2, header=header, points=[])
        with patch('workbench.runtime.ros.Bool', create=True, side_effect=SimpleNamespace), \
             patch('workbench.runtime.ros.String', create=True, side_effect=SimpleNamespace), \
             patch('workbench.runtime.ros.Twist', create=True, side_effect=SimpleNamespace):
            self.assertTrue(bridge.publish_action('nav_execute'))
            bridge.bridge_status.payload = True
            bridge._stamp.return_value = 30.0
            bridge._motion_tick()
            bridge._motion_heartbeat.publish.assert_called_once()
            bridge._on_local_trajectory(cancel)
            bridge._motion_tick()
            bridge._motion_heartbeat.publish.assert_called_once()
            self.assertFalse(bridge._enable_pub.publish.call_args.args[0].data)
            self.assertFalse(bridge.snapshot()['motion_test']['active'])
            self.assertIn('SCAN 已撤销', bridge.snapshot()['motion_test']['reason'])

    def test_failed_stop_channel_does_not_skip_other_channels(self):
        bridge = RosBridge(autostart=False)
        bridge._node = object()
        bridge._action_pub = Mock()
        bridge._action_pub.publish.side_effect = RuntimeError('action unavailable')
        bridge._enable_pub = Mock()
        bridge._odom_pub = Mock()
        bridge._stop_pub = Mock()
        with patch('workbench.runtime.ros.Bool', create=True, side_effect=lambda **kw: SimpleNamespace(**kw)), \
             patch('workbench.runtime.ros.String', create=True, side_effect=SimpleNamespace), \
             patch('workbench.runtime.ros.Twist', create=True, side_effect=SimpleNamespace):
            self.assertFalse(bridge.publish_stop())
            bridge._enable_pub.publish.assert_called_once()
            bridge._stop_pub.publish.assert_called_once()
