"""ROS 数据层的测试。用假消息对象，不初始化 rclpy。"""

from __future__ import annotations

import math
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.runtime.ros import (
    CloudSample,
    OdometrySample,
    PathSample,
    RosBridge,
    TopicState,
    _quat_to_rpy,
    _quat_to_yaw,
)


def quat_from_yaw(yaw: float):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def make_odometry_msg(x=1.0, y=2.0, z=0.3, yaw=0.0):
    qx, qy, qz, qw = quat_from_yaw(yaw)
    return SimpleNamespace(
        header=SimpleNamespace(frame_id="camera_init", stamp=SimpleNamespace(sec=100, nanosec=0)),
        child_frame_id="body",
        pose=SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=x, y=y, z=z),
            orientation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw),
        )),
    )


def make_cloud_msg(width=1000, height=1, frame="camera_init", sec=100):
    """构造一个点数可控的 PointCloud2 桩件。

    带 data 与 fields：_extract_points 会真的去解 xyz，
    缺了会抛 AttributeError。
    """
    import struct as _struct

    fields = [
        SimpleNamespace(name="x", offset=0),
        SimpleNamespace(name="y", offset=4),
        SimpleNamespace(name="z", offset=8),
    ]
    total = width * height
    buffer = bytearray()
    for i in range(total):
        buffer += _struct.pack("<fff", float(i), float(i) * 2, 0.5)
    return SimpleNamespace(
        width=width, height=height,
        header=SimpleNamespace(frame_id=frame,
                               stamp=SimpleNamespace(sec=sec, nanosec=0)),
        fields=fields,
        point_step=12,
        data=bytes(buffer),
    )


def make_string_msg(payload: str):
    return SimpleNamespace(data=payload)


def make_path_msg(points, frame="map", yaw=0.0):
    qx, qy, qz, qw = quat_from_yaw(yaw)
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame,
                               stamp=SimpleNamespace(sec=100, nanosec=0)),
        poses=[SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=p[0], y=p[1], z=p[2]),
            orientation=SimpleNamespace(x=qx, y=qy, z=qz, w=qw),
        )) for p in points],
    )


class QuaternionTests(unittest.TestCase):
    def test_identity_yaw_is_zero(self):
        self.assertAlmostEqual(_quat_to_yaw(0, 0, 0, 1), 0.0)

    def test_ninety_degrees(self):
        qx, qy, qz, qw = quat_from_yaw(math.pi / 2)
        self.assertAlmostEqual(_quat_to_yaw(qx, qy, qz, qw), math.pi / 2, places=6)

    def test_rpy_roundtrip(self):
        qx, qy, qz, qw = quat_from_yaw(0.7)
        roll, pitch, yaw = _quat_to_rpy(qx, qy, qz, qw)
        self.assertAlmostEqual(roll, 0.0, places=6)
        self.assertAlmostEqual(pitch, 0.0, places=6)
        self.assertAlmostEqual(yaw, 0.7, places=6)


class TopicStateTests(unittest.TestCase):
    def test_empty_is_stale(self):
        state = TopicState()
        self.assertIsNone(state.age())
        self.assertFalse(state.fresh())

    def test_fresh_within_window(self):
        state = TopicState(payload=1, received_at=time.monotonic(), count=1)
        self.assertTrue(state.fresh(max_age=3.0))

    def test_stale_after_window(self):
        state = TopicState(payload=1, received_at=time.monotonic() - 10, count=1)
        self.assertFalse(state.fresh(max_age=3.0))
        self.assertGreater(state.age(), 9)


class OdometrySampleTests(unittest.TestCase):
    def test_extracts_fields(self):
        sample = OdometrySample.from_msg(make_odometry_msg(x=3.5, y=-1.2, z=0.4, yaw=1.0))
        self.assertAlmostEqual(sample.x, 3.5)
        self.assertAlmostEqual(sample.y, -1.2)
        self.assertAlmostEqual(sample.z, 0.4)
        self.assertAlmostEqual(sample.yaw, 1.0)
        self.assertEqual(sample.frame_id, "camera_init")
        self.assertEqual(sample.child_frame_id, "body")


class BridgeCallbackTests(unittest.TestCase):
    """直接调回调，绕过 rclpy。"""

    def setUp(self):
        self.bridge = RosBridge(autostart=False)

    def test_odometry_cached(self):
        self.bridge._on_odometry(make_odometry_msg(x=1, y=2, z=3, yaw=0.5))
        sample = self.bridge.odometry_sample()
        self.assertIsNotNone(sample)
        self.assertAlmostEqual(sample.x, 1.0)
        self.assertEqual(self.bridge.odometry.count, 1)

    def test_cloud_cached(self):
        self.bridge._on_cloud(make_cloud_msg(width=4200))
        snap = self.bridge.snapshot()
        self.assertEqual(snap["cloud"]["count"], 4200)
        self.assertTrue(snap["cloud"]["fresh"])

    def test_localization_json_decoded(self):
        self.bridge._on_localization(make_string_msg('{"accepted": true, "fitness": 0.92}'))
        self.assertTrue(self.bridge.localization()["accepted"])
        self.assertAlmostEqual(self.bridge.localization()["fitness"], 0.92)

    def test_localization_non_json_falls_back_to_empty_dict(self):
        self.bridge._on_localization(make_string_msg("not json"))
        self.assertEqual(self.bridge.localization(), {})
        # 原始文本仍可取回，便于排查格式问题
        self.assertEqual(self.bridge.localization_text(), "not json")

    def test_path_records_last_point(self):
        self.bridge._on_path(make_path_msg([(0, 0, 0), (1, 2, 0.1)], yaw=1.2))
        self.assertAlmostEqual(self.bridge.snapshot()["path"]["last_yaw"], 1.2)
        sample = self.bridge.path_sample()
        self.assertEqual(sample.count, 2)
        self.assertAlmostEqual(sample.last_point[0], 1.0)
        self.assertAlmostEqual(sample.last_point[2], 0.1)

    def test_empty_path_is_handled(self):
        self.bridge._on_path(make_path_msg([]))
        sample = self.bridge.path_sample()
        self.assertEqual(sample.count, 0)
        self.assertIsNone(sample.last_point)

    def test_controller_status_decoded(self):
        self.bridge._on_controller(make_string_msg('{"mode": "track"}'))
        self.assertEqual(self.bridge.controller()["mode"], "track")


class SnapshotTests(unittest.TestCase):
    def test_graph_uses_actual_namespaces_and_preserves_duplicates(self):
        from unittest.mock import Mock
        bridge = RosBridge(autostart=False)
        bridge._node = Mock()
        bridge._node.get_node_names_and_namespaces.return_value = [
            ('laser_mapping', '/'), ('controller', '/robot'), ('controller', '/robot')]
        self.assertEqual(bridge.snapshot()['ros_nodes'],
                         ['/laser_mapping', '/robot/controller', '/robot/controller'])

    def test_unavailable_graph_is_unknown_not_empty(self):
        from unittest.mock import Mock
        bridge = RosBridge(autostart=False)
        self.assertIsNone(bridge.snapshot()['ros_nodes'])
        bridge._node = Mock()
        bridge._node.get_node_names_and_namespaces.side_effect = RuntimeError('graph unavailable')
        snapshot = bridge.snapshot()
        self.assertIsNone(snapshot['ros_nodes'])
        self.assertIn('graph unavailable', snapshot['ros_graph_error'])

    def setUp(self):
        self.bridge = RosBridge(autostart=False)

    def test_snapshot_without_data(self):
        snap = self.bridge.snapshot()
        self.assertIsNone(snap["odometry"])
        self.assertIsNone(snap["path"])
        self.assertEqual(snap["cloud"]["count"], 0)
        self.assertFalse(snap["cloud"]["fresh"])

    def test_snapshot_does_not_deadlock(self):
        """snapshot 持锁时不能再调加锁的访问器。"""
        self.bridge._on_odometry(make_odometry_msg())
        self.bridge._on_localization(make_string_msg('{"accepted": true}'))
        snap = self.bridge.snapshot()
        self.assertIsNotNone(snap["odometry"])
        self.assertTrue(snap["localization"]["accepted"])

    def test_snapshot_with_cloud_does_not_deadlock(self):
        """曾经在这里死锁：snapshot 持锁时调用 cloud_hz()，而它也要拿锁。

        改成 RLock 并拆出 _cloud_hz_locked 后才正常。用线程 + 超时守住。
        """
        import threading

        for _ in range(5):
            self.bridge._on_cloud(make_cloud_msg(width=100))
        done = threading.Event()
        holder = {}

        def run():
            holder["snap"] = self.bridge.snapshot()
            done.set()

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        self.assertTrue(done.wait(timeout=3.0), "snapshot 超时，疑似死锁")
        self.assertIn("hz", holder["snap"]["cloud"])

    def test_cloud_hz_computed(self):
        self.bridge._on_cloud(make_cloud_msg())
        self.bridge._on_cloud(make_cloud_msg())
        self.assertGreaterEqual(self.bridge.cloud_hz(), 0.0)

    def test_trajectory_accumulates(self):
        self.bridge._on_odometry(make_odometry_msg(x=0, y=0))
        self.bridge._on_odometry(make_odometry_msg(x=1, y=0))   # 位移 > 0.05
        self.bridge._on_odometry(make_odometry_msg(x=1.01, y=0))  # 太小，忽略
        traj = self.bridge.trajectory()
        self.assertEqual(len(traj), 2)

    def test_clear_trajectory(self):
        self.bridge._on_odometry(make_odometry_msg(x=0, y=0))
        self.bridge._on_odometry(make_odometry_msg(x=1, y=0))
        self.bridge.clear_trajectory()
        self.assertEqual(self.bridge.trajectory(), [])

    def test_snapshot_reports_age(self):
        self.bridge._on_odometry(make_odometry_msg())
        self.bridge.odometry.received_at -= 5.0
        snap = self.bridge.snapshot()
        self.assertGreater(snap["odometry"]["age"], 4)
        self.assertFalse(snap["odometry"]["fresh"])

    def test_scan_grid_is_on_demand_and_drops_previous_run(self):
        self.assertFalse(self.bridge._want_scan_grid_locked("inflated"))
        self.assertEqual(self.bridge.scan_grid("run1", ["inflated"]), {})
        self.assertTrue(self.bridge._want_scan_grid_locked("inflated"))
        self.assertFalse(self.bridge._want_scan_grid_locked("occupied"))
        now = self.bridge._stamp()
        layer = {"points": [[1, 2, 3]], "stamp": 1.0}
        self.bridge._scan_grid_layers["inflated"] = (now, layer)
        self.assertEqual(self.bridge.scan_grid("run1", ["inflated"]), {"inflated": layer})
        self.bridge._scan_grid_layers["inflated"] = (now - 2, layer)
        self.assertEqual(self.bridge.scan_grid("run1", ["inflated"]), {})
        self.bridge._scan_grid_layers["inflated"] = (now, layer)
        self.assertEqual(self.bridge.scan_grid("run2", ["inflated"]), {})

    def test_local_preview_only_surfaces_current_scan_trajectory(self):
        points = [SimpleNamespace(x=0, y=0, z=0), SimpleNamespace(x=1, y=1, z=0)]
        header = SimpleNamespace(frame_id="map", stamp=SimpleNamespace(sec=100, nanosec=0))
        msg = SimpleNamespace(source=2, traj_id=8, points=points, header=header)
        self.bridge.clear_path(goal_stamp_ns=101_000_000_000)
        self.bridge._on_local_trajectory(msg)
        self.assertIsNone(self.bridge.snapshot()["local_trajectory"])
        header.stamp.sec = 102
        self.bridge._on_local_trajectory(msg)
        self.assertEqual(self.bridge.snapshot()["local_trajectory"]["id"], 8)
        msg.points = []
        self.bridge._on_local_trajectory(msg)
        self.assertIsNone(self.bridge.snapshot()["local_trajectory"])

    def test_path_before_current_goal_is_ignored(self):
        self.bridge.clear_path(goal_stamp_ns=101_000_000_000)
        self.bridge._on_path(make_path_msg([(0, 0, 0), (1, 2, 0.1)]))
        self.assertIsNone(self.bridge.snapshot()["path"])

    def test_publish_without_node_fails_gracefully(self):
        self.assertFalse(self.bridge.publish_initial_pose(1, 2, 0.4, 0.0))
        self.assertFalse(self.bridge.publish_goal(1, 2, 0.4, 0.0))
        self.assertFalse(self.bridge.publish_stop())


class CloudSampleTests(unittest.TestCase):
    def test_count_is_width_times_height(self):
        sample = CloudSample(width=100, height=2, frame_id="f", stamp=0.0)
        self.assertEqual(sample.count, 200)


if __name__ == "__main__":
    unittest.main()
