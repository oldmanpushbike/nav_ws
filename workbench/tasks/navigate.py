"""导航任务：启动导航栈、下发目标、判断路径就绪、执行与停止。

与旧工作台的关键差别
- 「路径就绪」不能靠本地画线，必须等规划器真的发布 /planned_path
- 执行前要有定位有效 + 路径新鲜两个前提，缺一不可
- 停止是 nav_stop（重新规划后才能再执行），不是「沿原时间轴继续」
"""

from __future__ import annotations

from pathlib import Path
import uuid
from typing import Any

from .base import Task, TaskContext, TaskResult

_WS_ROOT = Path(__file__).resolve().parents[2]

#: 路径多久算过期。控制器轨迹超时是 3 秒，规划器会周期重发；
#: 30 秒还没新路径，说明规划器已经停了，此时执行等于盲目运动。
PATH_MAX_AGE = 30.0

#: 定位 fitness 低于这个值不允许执行。
MIN_FITNESS = 0.5


class NavigateTask(Task):
    """导航栈的生命周期。"""

    process_names = ("nav", "bridge")
    timeout = 3600.0

    def __init__(self, context: TaskContext):
        super().__init__(context)
        self._controller_mode = "unified"
        self._goal: dict | None = None
        self._stopped = False
        self._executing = False
        self._goal_revision = 0
        self.run_id = ""

    def _start(self, **kwargs: Any) -> TaskResult:
        project = kwargs.get("project")
        if project is None:
            return TaskResult.failure("请先选择地图项目")
        if not project.is_ready_for_nav():
            return TaskResult.failure("该项目还没有完成打包，不能用于导航")

        mode = str(kwargs.get("controller_mode", "unified")).lower()
        if mode not in ("unified", "unified_scan", "d1", "scan"):
            return TaskResult.failure(f"未知控制器: {mode}")
        self._controller_mode = mode
        self.run_id = uuid.uuid4().hex
        self._stopped = False
        self._goal = None
        self._executing = False

        # 让导航栈复用已有的 rosbridge（建图时已按需要拉起），
        # 避免两个实例抢 9090。launch_web 保持 false 就不会再起一个。
        args = ["ros2", "launch", str(_WS_ROOT / "scripts/workbench_navigation.launch.py"),
                f"controller_mode:={mode}", "launch_web:=false",
                f"package_path:={project.root if project.legacy else project.bundle_dir}"]
        # 启动栈仅用于预览，先撤销运动使能；只有明确执行才重新使能。
        if not self.context.publish_stop():
            return TaskResult.failure("无法禁用运动输出，拒绝启动导航栈")
        self.context.runtime.spawn("nav", args)
        return TaskResult.success("导航栈已启动", controller_mode=mode)

    # ── 目标 ──────────────────────────────────────────────
    def set_goal(self, x: float, y: float, z: float, yaw: float = 0.0,
                 frame_id: str = "map") -> TaskResult:
        if not self._active:
            return TaskResult.failure("导航栈还没启动")
        if not self.context.runtime.ros_ready():
            return TaskResult.failure("ROS 未就绪，无法下发目标")

        if self._executing:
            if not self.context.publish_stop():
                return TaskResult.failure("未能撤销上一目标的运动许可，拒绝更换目标")
            self._executing = False
            self._stopped = True
        if self.context.ros is not None and hasattr(self.context.ros, "clear_path"):
            self.context.ros.clear_path()
        published = self.context.publish_goal(x, y, z, yaw, frame_id)
        if not published:
            return TaskResult.failure("目标点发布失败，请检查 rosbridge")

        self._goal = dict(x=float(x), y=float(y), z=float(z),
                          yaw=float(yaw), frame_id=frame_id)
        self._stopped = False
        self._executing = False
        self._goal_revision += 1
        return TaskResult.success("目标已下发，等待规划结果", goal=self._goal)

    # ── 就绪判断 ──────────────────────────────────────────
    def readiness(self, status: dict) -> dict:
        """给出「能不能执行」的判断与原因，前端据此启用按钮。"""
        localization = status.get("localization") or {}
        accepted = bool(localization.get("accepted"))
        fitness = float(localization.get("fitness") or 0.0)

        path = status.get("path") or {}
        path_count = int(path.get("count") or 0)
        path_age = path.get("age")
        path_fresh = bool(path.get("fresh")) and (
            path_age is None or path_age <= PATH_MAX_AGE)

        reasons: list[str] = []
        if not self._active or not self.context.runtime.running("nav"):
            reasons.append("导航栈没有运行")
        if not accepted:
            reasons.append("定位未通过匹配")
        elif fitness < MIN_FITNESS:
            reasons.append(f"匹配度过低（{fitness:.2f} < {MIN_FITNESS}）")
        if path_count < 2:
            reasons.append("还没有规划路径")
        elif not path_fresh:
            reasons.append("路径已过期，请重新规划")
        if self._stopped:
            reasons.append("已停止，重新规划后才能执行")
        if self._goal is None:
            reasons.append("还没有设置目标点")
        elif path_count >= 2 and path.get("last_point"):
            endpoint = path["last_point"]
            if ((float(endpoint[0]) - self._goal["x"]) ** 2 +
                    (float(endpoint[1]) - self._goal["y"]) ** 2) ** 0.5 > 0.5:
                reasons.append("规划路径尚未对应当前目标")

        return {
            "ready": not reasons,
            "reasons": reasons,
            "localization_accepted": accepted,
            "fitness": round(fitness, 3),
            "path_points": path_count,
            "path_age": path_age,
        }

    def execute(self, status: dict) -> TaskResult:
        state = self.readiness(status)
        if not state["ready"]:
            return TaskResult.failure("不能执行：" + "；".join(state["reasons"]),
                                     readiness=state)

        if self._executing:
            return TaskResult.success("执行请求已提交，请查看控制器反馈", already_requested=True)
        published = self.context.publish_action("nav_execute")
        if not published:
            return TaskResult.failure("执行指令发送失败")
        self._stopped = False
        self._executing = True
        return TaskResult.success("已下发执行指令", readiness=state)

    def stop(self, *, full: bool = False) -> TaskResult:
        """停止运动。full=True 时连整个导航栈一起关掉。"""
        if not self._active and not self.context.runtime.running("nav"):
            return TaskResult.failure("导航栈没有运行")

        published = self.context.publish_stop()
        self._stopped = True
        self._executing = False
        if not published and not full:
            return TaskResult.failure("停止指令发送失败，请立即检查机器人控制链路")

        if full:
            held = self.context.runtime.stop("nav", "bridge")
            remaining = [name for name in self.process_names if self.context.runtime.running(name)]
            if held or remaining:
                self._active = bool(remaining)
                return TaskResult.failure("导航关闭未完成：" + "；".join(map(str, held + remaining)), remaining=remaining)
            self._active = False
            self._goal = None
            self.project = None
            self._started_at = None
            self.context.emit("task_stopped", {"task": type(self).__name__})
            message = "导航已关闭"
            if held:
                message += "，但端口仍被占用: " + ", ".join(held)
            return TaskResult.success(message, released_ports=held)

        return TaskResult.success(
            "已发送停车请求，等待控制反馈；需要重新规划才能再次执行",
            needs_replan=True,
        )

    @property
    def controller_mode(self) -> str:
        return self._controller_mode

    @property
    def goal(self) -> dict | None:
        return self._goal


class SpeedLimitTask:
    """运行时限速。参数下发到控制器，不改配置文件。"""

    MIN_SPEED = 0.05
    MAX_SPEED = 0.6

    def __init__(self, context: TaskContext):
        self.context = context

    def set(self, limit: float) -> TaskResult:
        if not (self.MIN_SPEED <= limit <= self.MAX_SPEED):
            return TaskResult.failure(
                f"限速应在 {self.MIN_SPEED}~{self.MAX_SPEED} m/s 之间，收到 {limit}")
        ok = self.context.publish_speed_limit(limit)
        if not ok:
            return TaskResult.failure("限速下发失败")
        return TaskResult.success("限速已更新", limit=limit)
