"""建图后处理任务：预处理、地面识别与找平、打包。

这一层负责「把原始点云变成可导航的地图包」，每一步都把产物写进项目对应
的阶段目录，并把阶段记进 project.json。旧的预处理/找平/打包脚本被复用，
不重写算法。

与旧工作台的区别：
- 产物落在项目目录（02_prepared / 03_leveled / 04_bundle）而不是散落的平铺目录
- 阶段进度记录在 project.json，可以从中断处继续
- 不覆盖上一阶段文件
"""

from __future__ import annotations

import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import Any

from .base import Task, TaskContext, TaskError, TaskResult

_WS_ROOT = Path(__file__).resolve().parents[2]
_SCRIPTS = _WS_ROOT / "scripts"
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))


def _stage_workspace(stage_dir: Path) -> TemporaryDirectory:
    """Write beside the final files so publishing needs only renames, not copies."""
    stage_dir.mkdir(parents=True, exist_ok=True)
    return TemporaryDirectory(prefix=".processing-", dir=stage_dir.resolve())


def _publish_pcd(scratch: Path, target: Path) -> None:
    produced = scratch / "localization.pcd"
    manifest = scratch / "processing.json"
    if not all(path.is_file() and path.stat().st_size for path in (produced, manifest)):
        raise ValueError("处理任务没有生成完整的点云和处理清单")
    manifest.replace(target.with_name("processing.json"))
    produced.replace(target)


def _ground_module():
    import workbench_ground  # noqa: PLC0415

    return workbench_ground


@dataclass
class GroundCandidate:
    """地面候选平面。前端要让用户目视确认，不能自动选。"""

    index: int
    height: float
    tilt: float
    count: int
    rmse: float
    plane: list[float]

    def to_dict(self) -> dict:
        return {
            "index": self.index,
            "height": round(self.height, 4),
            "tilt": round(self.tilt, 2),
            "count": self.count,
            "rmse": round(self.rmse, 4),
            "plane": self.plane,
        }


class PreprocessTask:
    """把 01_raw 的点云滤波 + 下采样到 02_prepared。"""

    def __init__(self, context: TaskContext):
        self.context = context

    def run(self, project: Any, source: Path | str | None = None,
            voxel: float = 0.05, timeout: float = 600.0) -> TaskResult:
        if project.legacy:
            return TaskResult.failure("旧格式地图包只读，不能继续处理")

        if source is None:
            source_path = project.stage_pcd("raw")
            if source_path is None:
                return TaskResult.failure("01_raw 里没有 PCD，请先完成建图")
        else:
            source_path = Path(source)
            if not source_path.is_absolute():
                source_path = project.root / source_path
        if not source_path.is_file():
            return TaskResult.failure(f"找不到源文件: {source_path}")
        if not (0.01 <= voxel <= 0.5):
            return TaskResult.failure(f"下采样尺寸应在 0.01~0.5 米之间，收到 {voxel}")

        target = project.prepared_dir / "prepared.pcd"
        try:
            with _stage_workspace(project.prepared_dir) as scratch:
                proc = subprocess.run(
                    [sys.executable, str(_SCRIPTS / "workbench_process.py"),
                     str(source_path), str(voxel), "--output-dir", scratch],
                    capture_output=True, text=True, timeout=timeout,
                )
                if proc.returncode == -9:
                    return TaskResult.failure("PCD 处理进程被系统终止（可能内存不足），原始文件已保留")
                if proc.returncode != 0:
                    detail = (proc.stderr or proc.stdout or "").strip().splitlines()
                    return TaskResult.failure(
                        "PCD 处理失败" + (f": {detail[-1]}" if detail else "，请查看日志"))
                _publish_pcd(Path(scratch), target)
        except subprocess.TimeoutExpired:
            return TaskResult.failure("PCD 处理超时，原始文件已保留")
        except (OSError, ValueError) as exc:
            return TaskResult.failure(f"PCD 处理失败: {exc}")

        project.mark_stage("prepared", source=source_path.name, voxel=voxel,
                           output=target.name, processing_order="filter_then_voxel")
        return TaskResult.success("预处理完成", file=str(target), voxel=voxel)

    # ── 地面 ──────────────────────────────────────────────
    def propose_ground(self, project: Any, source: Path | str | None = None,
                       limit: int = 6) -> TaskResult:
        if project.legacy:
            return TaskResult.failure("旧格式地图包只读")
        pcd = self._current_pcd(project, source)
        if pcd is None:
            return TaskResult.failure("没有可用的 PCD")
        try:
            raw = _ground_module().propose(pcd)
        except Exception as exc:              # noqa: BLE001 - 交给上层提示用户
            return TaskResult.failure(f"地面识别失败: {exc}")

        candidates = [
            GroundCandidate(
                index=index,
                height=float(item["height"]),
                tilt=float(item["tilt"]),
                count=int(item["count"]),
                rmse=float(item["rmse"]),
                plane=[float(v) for v in item["plane"]],
            )
            for index, item in enumerate(raw[:limit])
        ]
        self.context.emit("ground_candidates", {"count": len(candidates)})
        return TaskResult.success(
            f"找到 {len(candidates)} 个候选平面，请目视确认",
            candidates=[c.to_dict() for c in candidates],
        )

    def level(self, project: Any, candidate_index: int,
              source: Path | str | None = None) -> TaskResult:
        if project.legacy:
            return TaskResult.failure("旧格式地图包只读")
        pcd = self._current_pcd(project, source)
        if pcd is None:
            return TaskResult.failure("没有可用的 PCD")

        try:
            raw = _ground_module().propose(pcd)
        except Exception as exc:              # noqa: BLE001
            return TaskResult.failure(f"地面识别失败: {exc}")
        if not 0 <= candidate_index < len(raw):
            return TaskResult.failure(
                f"候选编号超出范围（共 {len(raw)} 个），请重新识别地面")

        target = project.leveled_dir / "localization.pcd"
        try:
            with _stage_workspace(project.leveled_dir) as scratch:
                _ground_module().level(pcd, raw[candidate_index], project.root.parent.resolve(),
                                       output_dir=Path(scratch))
                _publish_pcd(Path(scratch), target)
        except Exception as exc:              # noqa: BLE001
            return TaskResult.failure(f"找平失败: {exc}")

        candidate = raw[candidate_index]
        project.mark_stage("leveled", ground_height=float(candidate["height"]),
                           tilt=float(candidate["tilt"]), source=Path(pcd).name)
        return TaskResult.success("已找平", file=str(target))

    def _current_pcd(self, project: Any, source: Path | str | None) -> Path | None:
        if source is not None:
            path = Path(source)
            return path if path.is_absolute() else project.root / path
        for directory in (project.prepared_dir, project.leveled_dir, project.raw_dir):
            for name in ("prepared.pcd", "localization.pcd", "scans.pcd"):
                candidate = directory / name
                if candidate.is_file():
                    return candidate
            found = sorted(directory.glob("*.pcd"))
            if found:
                return found[0]
        return None


class PackageTask:
    """把找平后的点云打成导航包（定位图 + OctoMap + 规划层）。"""

    def __init__(self, context: TaskContext):
        self.context = context

    def run(self, project: Any, resolution: float = 0.3,
            robot_radius: float = 0.25, timeout: float = 900.0) -> TaskResult:
        if project.legacy:
            return TaskResult.failure("旧格式地图包只读")
        if not (0.1 <= resolution <= 0.5):
            return TaskResult.failure(f"分辨率应在 0.1~0.5 米之间，收到 {resolution}")
        if not (0.2 <= robot_radius <= 1.5):
            return TaskResult.failure(f"车体半径应在 0.2~1.5 米之间，收到 {robot_radius}")

        source = project.stage_pcd("leveled")
        if source is None:
            return TaskResult.failure("请先完成地面找平（03_leveled 为空）")

        try:
            with _stage_workspace(project.bundle_dir) as scratch:
                proc = subprocess.run(
                    [sys.executable, str(_SCRIPTS / "workbench_package.py"), str(source),
                     "--resolution", str(resolution), "--radius", str(robot_radius),
                     "--output-dir", scratch], capture_output=True, text=True, timeout=timeout,
                )
                if proc.returncode != 0:
                    detail = (proc.stderr or proc.stdout or "").strip().splitlines()
                    hint = "（车体半径应包含实际余量）"
                    return TaskResult.failure(
                        "生成地图包失败" + (f": {detail[-1]}" if detail else "") + hint)
                _publish_bundle(Path(scratch), project.bundle_dir)
        except subprocess.TimeoutExpired:
            return TaskResult.failure("打包超时，请检查日志")
        except (OSError, ValueError) as exc:
            return TaskResult.failure(f"生成地图包失败: {exc}")

        project.mark_stage("bundle", resolution=resolution,
                           robot_radius=robot_radius)
        return TaskResult.success(
            "地图包已生成",
            bundle=str(project.bundle_dir),
            localization_pcd=str(project.bundle_dir / "localization.pcd"),
        )


def _publish_bundle(source: Path, target: Path) -> None:
    """更新产物但保留点位；清单最后发布，避免轮询读到混合地图包。"""
    required = ("bundle.json", "localization.pcd", "map.bt", "occupied_preview.npz",
                "navigation/meta.yaml", "navigation/octomap_msg.npz", "navigation/layers.npz")
    if not all((source / name).is_file() and (source / name).stat().st_size for name in required):
        raise ValueError("本次任务没有生成完整的导航地图包")
    manifest = target / "bundle.json"
    manifest.unlink(missing_ok=True)
    for item in list(source.rglob("*")):
        relative = item.relative_to(source)
        if relative.parts[0] in ("bundle.json", "poses.json") or not item.is_file():
            continue
        destination = target / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        item.replace(destination)
    (source / "bundle.json").replace(manifest)
