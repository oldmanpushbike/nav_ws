"""ROS 数据层：订阅缓存、发布、TF 查询。

设计要点
- 只缓存**最新一帧**到内存，不做历史队列。上层要的是「现在是什么状态」。
- 每个话题独立记录到达时间，便于上层判断数据是否新鲜，而不是各子系统
  各写一套超时逻辑。
- 断线/无节点时不阻塞、不抛异常：`snapshot()` 永远返回一个可用字典，
  缺什么就少什么，由调用方决定怎么提示。
- 发布失败（rosbridge 没起来）只记录错误，不打断业务动作。

这一层不关心「谁在跑地图」「谁在导航」，只做 ROS 读写。
"""

from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any

try:                                          # 允许纯离线测试时没有 rclpy
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String, Bool
    _ROS_AVAILABLE = True
except ImportError:                           # pragma: no cover - 只在无 ROS 环境触发
    _ROS_AVAILABLE = False

#: 超过这个秒数没收到数据就认为话题已停止。
DEFAULT_STALE_AFTER = 3.0

#: 每帧最多保留多少点供 HTTP 预览。前端按 2Hz 拉取，多了浪费带宽。
MAX_CLOUD_POINTS = 20000


@dataclass
class TopicState:
    """一个话题的最新值及其到达时间。"""

    payload: Any = None
    received_at: float = 0.0
    count: int = 0
    error: str = ""
    stamp: float = 0.0
    """消息自带的时间戳（ROS 时间），用于判断路径新旧。"""

    def age(self, now: float | None = None) -> float | None:
        if not self.count:
            return None
        return (now if now is not None else time.monotonic()) - self.received_at

    def fresh(self, max_age: float = DEFAULT_STALE_AFTER,
              now: float | None = None) -> bool:
        age = self.age(now)
        return age is not None and age <= max_age


def _extract_points(msg: Any, limit: int = MAX_CLOUD_POINTS) -> list[list[float]]:
    """从 PointCloud2 里取出 x/y/z，按步长抽稀到 limit 条。

    走 struct 解包而不是 numpy，避免为了预览引入重依赖；
    每帧 2 万点以内，耗时在毫秒级。
    """
    import struct

    if not msg.data or not msg.fields:
        return []
    offsets = {f.name: f.offset for f in msg.fields}
    if not {"x", "y", "z"} <= offsets.keys():
        return []

    step_bytes = int(msg.point_step)
    total = int(msg.width) * int(msg.height)
    if step_bytes <= 0 or total <= 0:
        return []

    stride = max(1, total // limit)
    raw = msg.data
    ox, oy, oz = offsets["x"], offsets["y"], offsets["z"]
    out: list[list[float]] = []
    for index in range(0, total, stride):
        base = index * step_bytes
        if base + oz + 4 > len(raw):
            break
        try:
            x = struct.unpack_from("<f", raw, base + ox)[0]
            y = struct.unpack_from("<f", raw, base + oy)[0]
            z = struct.unpack_from("<f", raw, base + oz)[0]
        except struct.error:
            break
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            out.append([round(x, 3), round(y, 3), round(z, 3)])
    return out


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)

    sinp = 2.0 * (w * y - z * x)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


@dataclass
class OdometrySample:
    x: float
    y: float
    z: float
    yaw: float
    roll: float
    pitch: float
    frame_id: str
    child_frame_id: str

    @classmethod
    def from_msg(cls, msg: Any) -> OdometrySample:
        pose = msg.pose.pose
        roll, pitch, yaw = _quat_to_rpy(
            pose.orientation.x, pose.orientation.y,
            pose.orientation.z, pose.orientation.w,
        )
        return cls(
            x=float(pose.position.x), y=float(pose.position.y), z=float(pose.position.z),
            yaw=yaw, roll=roll, pitch=pitch,
            frame_id=msg.header.frame_id, child_frame_id=msg.child_frame_id,
        )


@dataclass
class CloudSample:
    width: int
    height: int
    frame_id: str
    stamp: float
    #: 抽稀后的点列 [[x, y, z], ...]，供 /api/cloud 直接返回
    points: list[list[float]] = field(default_factory=list)

    @property
    def count(self) -> int:
        return self.width * self.height


@dataclass
class PathSample:
    count: int
    frame_id: str
    last_point: tuple[float, float, float] | None
    stamp: float
    points: list = field(default_factory=list)


class RosBridge:
    """唯一与 ROS 打交道的地方。"""

    def __init__(self, node_name: str = "workbench_ros_bridge",
                 *, autostart: bool = True):
        # 用可重入锁：snapshot() 持锁时还会调用同类方法，
        # 普通 Lock 会直接死锁（已经踩过两次）。
        self._lock = threading.RLock()
        self._node: Any = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None
        self._errors: list[str] = []

        self.odometry = TopicState()
        self.cloud = TopicState()
        self.localization_status = TopicState()
        self.controller_status = TopicState()
        self.bridge_status = TopicState()
        self.planned_path = TopicState()
        self.goal = TopicState()

        self._odometry_sample: OdometrySample | None = None
        self._path_sample: PathSample | None = None

        # 轨迹：保留最近 N 个位姿，供前端画线
        self._trajectory: list[tuple[float, float, float]] = []
        self.max_trajectory = 2000

        # 点云到达频率估算
        self._cloud_times: list[float] = []

        self._node_name = node_name
        if autostart:
            self.start()

    # ── 生命周期 ──────────────────────────────────────────
    @property
    def available(self) -> bool:
        return _ROS_AVAILABLE

    @property
    def running(self) -> bool:
        return self._node is not None

    def start(self) -> bool:
        """启动订阅。失败只记录错误，不抛出——工作台仍应能显示界面。"""
        if not _ROS_AVAILABLE:
            self._errors.append("未安装 rclpy，ROS 功能不可用")
            return False
        if self._node is not None:
            return True
        try:
            if not rclpy.ok():
                rclpy.init()
            node = rclpy.create_node(self._node_name)

            sensor_qos = QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
            )

            node.create_subscription(Odometry, "/Odometry", self._on_odometry, sensor_qos)
            node.create_subscription(PointCloud2, "/cloud_registered",
                                     self._on_cloud, sensor_qos)
            node.create_subscription(String, "/workbench/localization_status",
                                     self._on_localization, 10)
            node.create_subscription(String, "/controller/status",
                                     self._on_controller, 10)
            node.create_subscription(Path, "/planned_path", self._on_path, 10)
            node.create_subscription(Bool, "/go2w_cmd_enabled", self._on_bridge, 10)

            self._odom_pub = node.create_publisher(Twist, "/web_cmd_vel", 10)
            self._stop_pub = node.create_publisher(Twist, "/cmd_vel", 10)
            self._enable_pub = node.create_publisher(Bool, "/go2w_cmd_enable", 10)
            self._pose_pub = node.create_publisher(
                PoseWithCovarianceStamped, "/initialpose", 10)
            self._goal_pub = node.create_publisher(
                PoseWithCovarianceStamped, "/web_goal", 10)
            self._action_pub = node.create_publisher(String, "/nav_action", 10)
            from std_msgs.msg import Float32
            self._speed_pub = node.create_publisher(Float32, "/nav_speed_limit", 10)

            executor = SingleThreadedExecutor()
            executor.add_node(node)
            thread = threading.Thread(target=executor.spin, name="ros-bridge", daemon=True)
            thread.start()

            self._node, self._executor, self._thread = node, executor, thread
            return True
        except Exception as exc:              # noqa: BLE001 - 初始化失败不应让工作台崩溃
            self._errors.append(f"ROS 启动失败: {exc}")
            return False

    def stop(self) -> None:
        if self._executor is not None:
            try:
                self._executor.shutdown()
            except Exception:                 # noqa: BLE001
                pass
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:                 # noqa: BLE001
                pass
        self._node = self._executor = self._thread = None

    # ── 回调 ──────────────────────────────────────────────
    def _stamp(self) -> float:
        return time.monotonic()

    def _on_odometry(self, msg: Any) -> None:
        sample = OdometrySample.from_msg(msg)
        with self._lock:
            self._odometry_sample = sample
            self.odometry.payload = sample
            self.odometry.received_at = self._stamp()
            self.odometry.count += 1

            # 累积轨迹，位移太小就跳过，避免无意义的点
            if not self._trajectory:
                self._trajectory.append((sample.x, sample.y, sample.z))
            else:
                last = self._trajectory[-1]
                if math.hypot(sample.x - last[0], sample.y - last[1]) > 0.05:
                    self._trajectory.append((sample.x, sample.y, sample.z))
                    if len(self._trajectory) > self.max_trajectory:
                        self._trajectory = self._trajectory[-self.max_trajectory:]

    def _on_cloud(self, msg: Any) -> None:
        sample = CloudSample(
            width=int(msg.width), height=int(msg.height),
            frame_id=msg.header.frame_id,
            stamp=float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9,
            points=_extract_points(msg),
        )
        with self._lock:
            self.cloud.payload = sample
            self.cloud.received_at = self._stamp()
            self.cloud.count += 1
            now = time.monotonic()
            self._cloud_times.append(now)
            # 只保留最近 2 秒的样本算频率
            cutoff = now - 2.0
            self._cloud_times = [t for t in self._cloud_times if t >= cutoff]

    def _on_localization(self, msg: Any) -> None:
        payload: Any = msg.data
        try:
            payload = json.loads(msg.data)
        except (TypeError, json.JSONDecodeError):
            pass
        with self._lock:
            self.localization_status.payload = payload
            self.localization_status.received_at = self._stamp()
            self.localization_status.count += 1

    def _on_controller(self, msg: Any) -> None:
        payload: Any = msg.data
        try:
            payload = json.loads(msg.data)
        except (TypeError, json.JSONDecodeError):
            pass
        with self._lock:
            self.controller_status.payload = payload
            self.controller_status.received_at = self._stamp()
            self.controller_status.count += 1

    def _on_bridge(self, msg: Any) -> None:
        with self._lock:
            self.bridge_status.payload = bool(msg.data)
            self.bridge_status.received_at = self._stamp()
            self.bridge_status.count += 1

    def clear_path(self) -> None:
        with self._lock:
            self.planned_path = TopicState()
            self._path_sample = None

    def clear_runtime(self) -> None:
        self.clear_localization()
        self.clear_path()
        self.clear_cloud()
        with self._lock:
            self.controller_status = TopicState()
            self.goal = TopicState()

    def _on_path(self, msg: Any) -> None:
        poses = msg.poses
        last = None
        if poses:
            position = poses[-1].pose.position
            last = (float(position.x), float(position.y), float(position.z))
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        stride = max(1, -(-len(poses) // 2000))
        sampled = [[float(p.pose.position.x), float(p.pose.position.y), float(p.pose.position.z)]
                   for p in poses[::stride]]
        if last and (not sampled or sampled[-1] != list(last)):
            sampled.append(list(last))
        sample = PathSample(
            count=len(poses), frame_id=msg.header.frame_id,
            last_point=last, stamp=stamp, points=sampled,
        )
        with self._lock:
            self._path_sample = sample
            self.planned_path.payload = sample
            self.planned_path.received_at = self._stamp()
            self.planned_path.count += 1
            self.planned_path.stamp = stamp

    # ── 查询 ──────────────────────────────────────────────
    def odometry_sample(self) -> OdometrySample | None:
        with self._lock:
            return self._odometry_sample

    def path_sample(self) -> PathSample | None:
        with self._lock:
            return self._path_sample

    def trajectory(self) -> list[list[float]]:
        with self._lock:
            return [list(p) for p in self._trajectory]

    def cloud_sample(self) -> CloudSample | None:
        with self._lock:
            return self.cloud.payload

    def cloud_hz(self) -> float:
        with self._lock:
            return self._cloud_hz_locked()

    def _cloud_hz_locked(self) -> float:
        times = list(self._cloud_times)
        if len(times) < 2:
            return 0.0
        span = times[-1] - times[0]
        return round((len(times) - 1) / span, 1) if span > 0 else 0.0

    def clear_trajectory(self) -> None:
        with self._lock:
            self._trajectory = []

    def clear_cloud(self) -> None:
        """清掉缓存的点云与轨迹。

        保存/丢弃建图后，前一帧的点不该继续被前端画出来。
        """
        with self._lock:
            self.cloud.payload = None
            self.cloud.count = 0
            self._trajectory = []
            self._cloud_times = []
            self._odometry_sample = None

    def clear_localization(self) -> None:
        """新定位会话不得沿用上一张地图/上次启动的 accepted 与变换。"""
        with self._lock:
            self.localization_status = TopicState()

    def localization(self) -> dict:
        with self._lock:
            return self._localization_locked()

    def controller(self) -> dict:
        with self._lock:
            return self._controller_locked()

    # 下面两个不加锁，供已持锁的 snapshot() 使用。threading.Lock 不可重入，
    # 在 snapshot() 里再调加锁版本会直接死锁。
    def _localization_locked(self) -> dict:
        payload = self.localization_status.payload
        if not isinstance(payload, dict):
            return {}
        result = dict(payload)
        result["fresh"] = self.localization_status.fresh()
        result["age"] = self.localization_status.age()
        if not result["fresh"]:
            result["accepted"] = False
            result["reason"] = "定位状态已过期"
        return result

    def _controller_locked(self) -> dict:
        payload = self.controller_status.payload
        if not isinstance(payload, dict):
            return {}
        return {**payload, "fresh": self.controller_status.fresh(), "age": self.controller_status.age()}

    def localization_text(self) -> str:
        """原始状态文本，解码失败时用于排查。"""
        with self._lock:
            payload = self.localization_status.payload
            return payload if isinstance(payload, str) else ""

    def snapshot(self) -> dict:
        """一次性取回全部状态，供 /api/status 使用。"""
        now = time.monotonic()
        # ROS 图是节点存在性的唯一来源，不能用 PID、端口或收到点云代替。
        nodes = None
        graph_error = ""
        node = self._node
        if node is not None:
            try:
                nodes = sorted(
                    (namespace.rstrip("/") + "/" + name)
                    for name, namespace in node.get_node_names_and_namespaces()
                )
            except Exception as exc:  # 节点退出或 DDS 图暂时不可读时报告未知
                graph_error = str(exc)
        with self._lock:
            odom = self._odometry_sample
            path = self._path_sample
            cloud = self.cloud
            odom_age = self.odometry.age(now)
            cloud_age = cloud.age(now)
            path_age = self.planned_path.age(now)
            hz = self._cloud_hz_locked()
            localization = self._localization_locked()
            map_pose = None
            map_trajectory = []
            if odom and localization.get("accepted") and localization.get("transform"):
                from .transforms import body_pose_in_map
                try:
                    map_pose = body_pose_in_map(localization["transform"], {
                        "x": odom.x, "y": odom.y, "z": odom.z,
                        "roll": odom.roll, "pitch": odom.pitch, "yaw": odom.yaw,
                        "fresh": self.odometry.fresh(now=now),
                    })
                    map_pose.update(fresh=True, frame_id="map", child_frame_id=odom.child_frame_id)
                    transform = localization["transform"]
                    map_trajectory = [[sum(transform[i][k] * point[k] for k in range(3)) + transform[i][3]
                                       for i in range(3)] for point in self._trajectory]
                except (ValueError, TypeError, KeyError, IndexError):
                    map_pose = None
            return {
                "ros_available": _ROS_AVAILABLE,
                "ros_running": self._node is not None,
                "ros_nodes": nodes,
                "ros_graph_error": graph_error,
                "errors": list(self._errors[-5:]),
                "odometry": None if odom is None else {
                    "x": round(odom.x, 4), "y": round(odom.y, 4), "z": round(odom.z, 4),
                    "yaw": round(odom.yaw, 4),
                    "roll": round(odom.roll, 4), "pitch": round(odom.pitch, 4),
                    "frame_id": odom.frame_id,
                    "fresh": self.odometry.fresh(now=now),
                    "age": None if odom_age is None else round(odom_age, 3),
                },
                "cloud": {
                    "count": cloud.payload.count if cloud.payload else 0,
                    "frame_id": cloud.payload.frame_id if cloud.payload else "",
                    "fresh": cloud.fresh(now=now),
                    "age": None if cloud_age is None else round(cloud_age, 3),
                    "hz": hz,
                },
                "trajectory": [list(p) for p in self._trajectory],
                "localization": localization,
                "map_pose": map_pose,
                "map_trajectory": map_trajectory,
                "controller": self._controller_locked(),
                "command_bridge": {"enabled": self.bridge_status.payload,
                                   "fresh": self.bridge_status.fresh(),
                                   "age": self.bridge_status.age()},
                "path": None if path is None else {
                    "count": path.count,
                    "last_point": path.last_point,
                    "points": path.points, "frame_id": path.frame_id,
                    "stamp": path.stamp,
                    "fresh": self.planned_path.fresh(now=now),
                    "age": None if path_age is None else round(path_age, 3),
                },
            }

    # ── 发布 ──────────────────────────────────────────────
    def publish_initial_pose(self, x: float, y: float, z: float,
                             yaw: float, frame_id: str = "map") -> bool:
        return self._publish_pose("pose", x, y, z, yaw, frame_id)

    def publish_goal(self, x: float, y: float, z: float,
                     yaw: float, frame_id: str = "map") -> bool:
        return self._publish_pose("goal", x, y, z, yaw, frame_id)

    def _publish_pose(self, which: str, x: float, y: float, z: float,
                      yaw: float, frame_id: str) -> bool:
        if self._node is None:
            return False
        try:
            publisher = self._pose_pub if which == "pose" else self._goal_pub
            msg = PoseWithCovarianceStamped()
            msg.header.stamp = self._node.get_clock().now().to_msg()
            msg.header.frame_id = frame_id
            msg.pose.pose.position.x = float(x)
            msg.pose.pose.position.y = float(y)
            msg.pose.pose.position.z = float(z)
            half = yaw / 2.0
            msg.pose.pose.orientation.z = math.sin(half)
            msg.pose.pose.orientation.w = math.cos(half)
            publisher.publish(msg)
            return True
        except Exception as exc:              # noqa: BLE001
            self._errors.append(f"发布位姿失败: {exc}")
            return False

    def publish_action(self, action: str, payload: dict | None = None) -> bool:
        """把动作转给控制器。控制器订阅 /nav_action，消息为 JSON 字符串。"""
        if self._node is None:
            return False
        try:
            msg = String()
            msg.data = json.dumps({"action": action, **(payload or {})},
                                  ensure_ascii=False)
            if action == "nav_execute":
                self._enable_pub.publish(Bool(data=True))
            self._action_pub.publish(msg)
            return True
        except Exception as exc:              # noqa: BLE001
            self._errors.append(f"发布动作失败: {exc}")
            return False

    def publish_speed_limit(self, limit: float) -> bool:
        if self._node is None:
            return False
        try:
            from std_msgs.msg import Float32
            self._speed_pub.publish(Float32(data=float(limit)))
            return True
        except Exception as exc:              # noqa: BLE001
            self._errors.append(f"发布限速失败: {exc}")
            return False

    def publish_stop(self) -> bool:
        if self._node is None:
            return False
        results = [self.publish_action("nav_stop")]
        # 每条尽力发送，某一条失败不能阻止其余停车通道。
        for publisher, message in (
            (self._enable_pub, Bool(data=False)),
            (self._odom_pub, Twist()), (self._stop_pub, Twist()),
        ):
            try:
                publisher.publish(message)
                results.append(True)
            except Exception as exc:  # noqa: BLE001
                self._errors.append(f"发布停车失败: {exc}")
                results.append(False)
        return all(results)
