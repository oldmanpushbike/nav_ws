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

import json
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from .base import Task, TaskContext, TaskError, TaskResult

_WS_ROOT = Path(__file__).resolve().parents[2]
_SCRIPTS = _WS_ROOT / "scripts"
if str(_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(_SCRIPTS))


def _atomic_copy(source: Path, target: Path) -> None:
    """取消发生在复制中途时，不破坏上一次已完成的产物。"""
    temporary = target.with_name(target.name + ".pending")
    shutil.copy2(source, temporary)
    temporary.replace(target)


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
            raw = sorted(project.raw_dir.glob("*.pcd"))
            if not raw:
                return TaskResult.failure("01_raw 里没有 PCD，请先完成建图")
            source_path = raw[0]
        else:
            source_path = Path(source)
        if not source_path.is_absolute():
            source_path = project.root / source_path
        if not source_path.is_file():
            return TaskResult.failure(f"找不到源文件: {source_path}")
        if not (0.01 <= voxel <= 0.5):
            return TaskResult.failure(f"下采样尺寸应在 0.01~0.5 米之间，收到 {voxel}")

        target = project.prepared_dir / "prepared.pcd"
        proc = subprocess.run(
            [sys.executable, str(_SCRIPTS / "workbench_process.py"),
             str(source_path), str(voxel)],
            capture_output=True, text=True, timeout=timeout,
        )
        if proc.returncode != 0:
            detail = (proc.stderr or proc.stdout or "").strip().splitlines()
            return TaskResult.failure(
                "PCD 处理失败" + (f": {detail[-1]}" if detail else "，请查看日志"))

        produced = _find_latest_pcd(_WS_ROOT / "maps", since=source_path)
        if produced is None:
            return TaskResult.failure("处理完成但没有找到输出文件")
        _atomic_copy(produced, target)

        project.mark_stage("prepared", source=source_path.name, voxel=voxel,
                           output=target.name)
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

        try:
            # level() 返回 maps 下的相对路径，指向 leveled_* 目录里的 PCD
            produced = Path(_WS_ROOT / "maps" / _ground_module().level(
                pcd, raw[candidate_index], project.root.parent))
        except Exception as exc:              # noqa: BLE001
            return TaskResult.failure(f"找平失败: {exc}")

        if not produced.is_file():
            return TaskResult.failure(f"找平后没有生成文件: {produced}")
        target = project.leveled_dir / "localization.pcd"
        _atomic_copy(produced, target)
        transform_file = produced.parent / "processing.json"
        if transform_file.is_file():
            _atomic_copy(transform_file, project.leveled_dir / "processing.json")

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


def _find_latest_pcd(root: Path, since: Path) -> Path | None:
    """预处理脚本会输出到 maps/prepared_* 或类似目录，取最新的一个。"""
    if not root.is_dir():
        return None
    baseline = since.stat().st_mtime if since.is_file() else 0.0
    newest: tuple[float, Path] | None = None
    for directory in root.iterdir():
        if not directory.is_dir():
            continue
        for pcd in directory.glob("*.pcd"):
            mtime = pcd.stat().st_mtime
            if mtime >= baseline and (newest is None or mtime > newest[0]):
                newest = (mtime, pcd)
    return newest[1] if newest else None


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

        source = project.leveled_dir / "localization.pcd"
        if not source.is_file():
            return TaskResult.failure("请先完成地面找平（03_leveled 为空）")

        command = [
            sys.executable, str(_SCRIPTS / "workbench_package.py"),
            str(source),
            "--resolution", str(resolution),
            "--radius", str(robot_radius),
        ]
        try:
            proc = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
        except subprocess.TimeoutExpired:
            return TaskResult.failure("打包超时，请检查日志")

        if proc.returncode != 0:
            detail = (proc.stderr or proc.stdout or "").strip().splitlines()
            hint = "（车体半径应包含实际余量）"
            return TaskResult.failure(
                "生成地图包失败" + (f": {detail[-1]}" if detail else "") + hint)

        # 打包脚本输出到 bundle_* 目录，搬进项目的 04_bundle
        produced = _find_bundle_dir(project.root.parent, since=source)
        if produced is None:
            return TaskResult.failure("打包完成但没有找到输出目录")
        _merge_tree(produced, project.bundle_dir)

        project.mark_stage("bundle", resolution=resolution,
                           robot_radius=robot_radius)
        return TaskResult.success(
            "地图包已生成",
            bundle=str(project.bundle_dir),
            localization_pcd=str(project.bundle_dir / "localization.pcd"),
        )


def _find_bundle_dir(root: Path, since: Path) -> Path | None:
    baseline = since.stat().st_mtime if since.is_file() else 0.0
    newest: tuple[float, Path] | None = None
    for directory in root.iterdir():
        if not directory.is_dir() or not directory.name.startswith("bundle_"):
            continue
        marker = directory / "localization.pcd"
        if not marker.is_file():
            continue
        mtime = marker.stat().st_mtime
        if mtime >= baseline and (newest is None or mtime > newest[0]):
            newest = (mtime, directory)
    return newest[1] if newest else None


def _merge_tree(source: Path, target: Path) -> None:
    """把打包产物搬进项目目录。目标已存在时不覆盖非空文件。"""
    target.mkdir(parents=True, exist_ok=True)
    for item in source.iterdir():
        destination = target / item.name
        if item.is_dir():
            _merge_tree(item, destination)
        elif not destination.exists():
            _atomic_copy(item, destination)
