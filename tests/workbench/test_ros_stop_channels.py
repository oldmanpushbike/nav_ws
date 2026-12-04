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
            self.assertTrue(bridge.publish_action('nav_execute'))
            self.assertTrue(bridge._enable_pub.publish.call_args.args[0].data)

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
