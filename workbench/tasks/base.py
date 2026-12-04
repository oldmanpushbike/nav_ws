"""任务层的公共契约。

任务层只描述「做什么、按什么顺序做」，不碰 subprocess、不碰 HTTP。
运行时（进程、ROS）由 TaskContext 注入，便于测试时替换成假实现。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
from typing import Any, Callable, Protocol


class RuntimePort(Protocol):
    """任务层依赖的运行时能力。测试时用假实现替换。"""

    def spawn(self, name: str, args: list[str], *, ports: tuple[int, ...] = ()) -> None: ...
    def stop(self, *names: str) -> list[str]: ...
    def running(self, name: str) -> bool: ...
    def snapshot(self) -> dict[str, Any]: ...
    def ros_ready(self) -> bool: ...


@dataclass
class TaskResult:
    """所有任务方法的统一返回。"""

    ok: bool
    message: str = ""
    data: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def success(cls, message: str = "", **data: Any) -> TaskResult:
        return cls(ok=True, message=message, data=data)

    @classmethod
    def failure(cls, message: str, **data: Any) -> TaskResult:
        return cls(ok=False, message=message, data=data)

    def to_dict(self) -> dict:
        payload: dict[str, Any] = {"ok": self.ok}
        if self.message:
            # 失败用 error，成功用 message：前端按 ok 分支取值即可
            payload["error" if not self.ok else "message"] = self.message
        payload.update(self.data)
        return payload


class TaskError(Exception):
    """任务层的业务错误，会带上给用户看的中文说明。"""


class RosPort(Protocol):
    """任务层依赖的 ROS 能力。测试时用假实现替换。"""

    def snapshot(self) -> dict[str, Any]: ...
    def publish_initial_pose(self, x: float, y: float, z: float,
                             yaw: float, frame_id: str = "map") -> bool: ...
    def publish_goal(self, x: float, y: float, z: float,
                     yaw: float, frame_id: str = "map") -> bool: ...
    def publish_stop(self) -> bool: ...


@dataclass
class TaskContext:
    """任务层可用的全部外部依赖。

    runtime 管进程、ros 管话题。任务层不直接接触 subprocess 与 rclpy，
    测试时把两者换成假实现即可完整验证状态机。
    """

    runtime: RuntimePort
    ros: Any = None                 # RosPort，离线测试可传假对象
    projects: Any = None            # ProjectStore
    clock: Callable[[], datetime] = datetime.now
    emit: Callable[[str, dict], None] = lambda event, payload: None

    def now_iso(self) -> str:
        return self.clock().isoformat(timespec="seconds")

    # ── ROS 门面 ──────────────────────────────────────────
    def ros_snapshot(self) -> dict[str, Any]:
        return self.ros.snapshot() if self.ros is not None else {}

    def publish_goal(self, x: float, y: float, z: float,
                     yaw: float = 0.0, frame_id: str = "map") -> bool:
        if self.ros is None:
            return False
        return bool(self.ros.publish_goal(x, y, z, yaw, frame_id))

    def publish_initial_pose(self, x: float, y: float, z: float,
                             yaw: float = 0.0, frame_id: str = "map") -> bool:
        if self.ros is None:
            return False
        return bool(self.ros.publish_initial_pose(x, y, z, yaw, frame_id))

    def publish_stop(self) -> bool:
        if self.ros is None:
            return False
        return bool(self.ros.publish_stop())

    def publish_action(self, action: str, payload: dict | None = None) -> bool:
        """把动作转给旧工作台的动作通道（导航栈、控制器在那边监听）。"""
        if self.ros is None or not hasattr(self.ros, "publish_action"):
            return False
        return bool(self.ros.publish_action(action, payload or {}))

    def publish_speed_limit(self, limit: float) -> bool:
        if self.ros is None or not hasattr(self.ros, "publish_speed_limit"):
            return False
        return bool(self.ros.publish_speed_limit(limit))


class Task:
    """任务基类：统一的状态机骨架。

    子类只实现 `_start` / `_stop`，超时与 idle 回退由基类保证，
    避免每个任务各写一套状态判断。
    """

    #: 进程名，用于 runtime 查询
    process_names: tuple[str, ...] = ()

    #: 最长运行时间（秒）。None 表示不限制。超时后状态视为失效。
    timeout: float | None = None

    def __init__(self, context: TaskContext):
        self.context = context
        self._active = False
        self._started_at: datetime | None = None
        self._last_error = ""
        self.project = None

    # ── 状态 ──────────────────────────────────────────────
    @property
    def active(self) -> bool:
        return self._active

    @property
    def last_error(self) -> str:
        return self._last_error

    def elapsed(self) -> float | None:
        if self._started_at is None:
            return None
        return (self.context.clock() - self._started_at).total_seconds()

    def expired(self) -> bool:
        if self.timeout is None:
            return False
        elapsed = self.elapsed()
        return elapsed is not None and elapsed > self.timeout

    def status(self) -> dict[str, Any]:
        alive = any(self.context.runtime.running(n) for n in self.process_names)
        return {
            "active": self._active,
            "processes_alive": alive,
            "started_at": self._started_at.isoformat(timespec="seconds")
            if self._started_at else None,
            "elapsed": round(self.elapsed(), 1) if self.elapsed() is not None else None,
            "timeout": self.timeout,
            "expired": self.expired(),
            "error": self._last_error,
        }

    # ── 生命周期 ──────────────────────────────────────────
    def start(self, **kwargs: Any) -> TaskResult:
        if self._active:
            return TaskResult.failure("任务已在进行中")
        self.project = kwargs.get("project")
        try:
            result = self._start(**kwargs)
        except TaskError as exc:
            self._last_error = str(exc)
            return TaskResult.failure(str(exc))
        if result.ok:
            self._active = True
            self._started_at = self.context.clock()
            self._last_error = ""
            self.context.emit("task_started", {"task": type(self).__name__})
        else:
            self._last_error = result.message
        return result

    def stop(self) -> TaskResult:
        try:
            released = self.context.runtime.stop(*self.process_names)
        except Exception as exc:                     # noqa: BLE001 - 停止必须尽力而为
            self._last_error = f"停止失败: {exc}"
            return TaskResult.failure(self._last_error)

        self._active = False
        self._started_at = None
        self.context.emit("task_stopped", {"task": type(self).__name__})
        result = TaskResult.success("已停止", released_ports=released)
        if released:
            result.message = f"已停止，但端口仍被占用: {', '.join(map(str, released))}"
        return result

    # ── 子类实现 ──────────────────────────────────────────
    def _start(self, **kwargs: Any) -> TaskResult:
        raise NotImplementedError
