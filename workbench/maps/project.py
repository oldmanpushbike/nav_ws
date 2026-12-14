"""地图项目目录：一个项目 = 一次建图及其后续所有处理产物。

目录约定（其它模块不得硬编码这些路径，一律走 Project 的属性）:

    maps/2026-05-10_门厅/
    ├── project.json
    ├── 01_raw/
    ├── 02_prepared/
    ├── 03_leveled/
    └── 04_bundle/

旧格式（bundle_20261113_161758 之类平铺目录）只读兼容，不迁移、不删除。
"""

from __future__ import annotations

import json
import re
import shutil
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

STAGE_ORDER = ("raw", "prepared", "leveled", "bundle")
_STAGE_PCD = dict(zip(STAGE_ORDER, ("scans.pcd", "prepared.pcd", "localization.pcd", "localization.pcd")))

#: 旧工作台留下的平铺目录前缀
LEGACY_PREFIXES = ("bundle_", "leveled_", "prepared_", "fastlio_")

#: 雷达离地高度的出厂估值（米）。首次 ICP 精化成功后会被实测值覆盖。
DEFAULT_RADAR_HEIGHT = 0.35

_SAFE_NAME = re.compile(r"[^\w\u4e00-\u9fff\-]+")
_FOLDER_DATE = re.compile(r"^\d{4}-\d{2}-\d{2}[_ -]+(?=\S)")


def _stamp() -> str:
    return datetime.now().strftime("%Y-%m-%d")


def slugify(name: str) -> str:
    """把用户输入变成目录名安全的片段。保留中文。"""
    cleaned = _SAFE_NAME.sub("_", name.strip()).strip("_")
    return cleaned or "未命名"


@dataclass
class Project:
    """一个地图项目。支持新格式（可写）与旧格式（只读）。"""

    root: Path
    name: str
    created: str = ""
    stage: str = "raw"
    stages: dict[str, Any] = field(default_factory=dict)
    radar_height: float = DEFAULT_RADAR_HEIGHT
    """雷达（body/IMU 原点）在 map 系中离地的高度。

    启动定位时 z 由「该处地面高度 + 本值」自动算出，用户不需要填 z。
    首次 ICP 精化成功后会用实测值改写，见 set_radar_height。
    """
    radar_height_source: str = "default"
    """default（出厂估值）或 refined（实测）。"""
    legacy: bool = False
    """True 表示旧平铺目录：可以读、可以用于导航，但不能继续处理。"""

    # ── 阶段目录 ──────────────────────────────────────────
    @property
    def raw_dir(self) -> Path:
        return self.root / "01_raw"

    @property
    def prepared_dir(self) -> Path:
        return self.root / "02_prepared"

    @property
    def leveled_dir(self) -> Path:
        return self.root / "03_leveled"

    @property
    def bundle_dir(self) -> Path:
        return self.root / "04_bundle"

    @property
    def navigation_bundle_dir(self) -> Path:
        return self.root if self.legacy else self.bundle_dir

    def navigation_radius(self) -> float:
        """Read the radius used to build this bundle; never guess for a saved map."""
        manifest = self.navigation_bundle_dir / "bundle.json"
        try:
            radius = json.loads(manifest.read_text(encoding="utf-8"))["robot_radius"]
        except (OSError, ValueError, KeyError, TypeError) as exc:
            raise ValueError("地图包缺少有效的规划半径，请按确认的安全半径重新打包") from exc
        if type(radius) not in (int, float) or not 0.2 <= radius <= 1.5:
            raise ValueError("地图包规划半径无效（应为 0.2–1.5 米），请重新打包")
        return float(radius)

    def navigation_package(self) -> Path | None:
        """Return the directory understood by map_package_manager, not the PCD bundle."""
        bundle = self.navigation_bundle_dir
        for directory in (bundle / "navigation", bundle):
            if all((directory / name).is_file()
                   for name in ("meta.yaml", "octomap_msg.npz", "layers.npz")):
                return directory
        return None

    @property
    def poses_file(self) -> Path:
        """点位文件位置。旧格式项目存在自己的根目录，不新建阶段目录。"""
        if self.legacy:
            return self.root / "poses.json"
        return self.bundle_dir / "poses.json"

    @property
    def project_file(self) -> Path:
        return self.root / "project.json"

    # ── 便捷查询 ──────────────────────────────────────────
    def dir_for(self, stage: str) -> Path:
        if stage not in STAGE_ORDER:
            raise ValueError(f"未知阶段: {stage}")
        return getattr(self, f"{stage}_dir")

    def localization_pcd(self) -> Path | None:
        """可用于定位/导航的 PCD。优先 bundle，其次 leveled。"""
        if self.legacy:
            candidate = self.root / "localization.pcd"
            return candidate if self._usable_pcd(candidate) else None
        for stage in ("bundle", "leveled"):
            if self.stage in STAGE_ORDER and STAGE_ORDER.index(stage) <= STAGE_ORDER.index(self.stage):
                candidate = self.stage_pcd(stage)
                if candidate is not None:
                    return candidate
        return None

    def is_ready_for_nav(self) -> bool:
        """导航需要 bundle（或旧格式的完整包）。"""
        return self.stage == "bundle" and self._bundle_available()

    def _bundle_available(self) -> bool:
        if self.stage_pcd("bundle") is None or self.navigation_package() is None:
            return False
        try:
            self.navigation_radius()
        except ValueError:
            return False
        return True

    def stage_pcd(self, stage: str) -> Path | None:
        if stage not in STAGE_ORDER:
            return None
        directory = self.root if self.legacy else self.dir_for(stage)
        preferred = directory / _STAGE_PCD[stage]
        if self._usable_pcd(preferred):
            return preferred
        # The navigation package has a fixed localization file contract.
        if stage == "bundle":
            return None
        return next((p for p in sorted(directory.glob("*.pcd")) if self._usable_pcd(p)), None)

    @staticmethod
    def _usable_pcd(path: Path) -> bool:
        try:
            return path.is_file() and path.stat().st_size > 0
        except FileNotFoundError:
            return False

    def infer_disk_stage(self) -> str:
        """Find the last available product; don't resurrect stale downstream outputs."""
        if self.legacy:
            return self.stage
        stage = "empty"
        latest = -1
        for candidate in STAGE_ORDER:
            pcd = self.stage_pcd(candidate)
            if pcd is None or (candidate == "bundle" and not self._bundle_available()):
                continue
            try:
                mtime = pcd.stat().st_mtime_ns
            except FileNotFoundError:
                continue
            if mtime >= latest:
                stage, latest = candidate, mtime
        return stage

    def poses_store(self):
        """该项目的命名点位存储。延迟导入避免循环依赖。"""
        from ..poses.store import PoseStore  # noqa: PLC0415

        return PoseStore(self.poses_file, self.localization_pcd())

    def pcd_candidates(self) -> list[Path]:
        """当前阶段可供预览/处理的 PCD 文件。"""
        if self.stage not in STAGE_ORDER:
            return []
        stage_dir = self.dir_for(self.stage) if not self.legacy else self.root
        if not stage_dir.is_dir():
            return []
        return sorted(p for p in stage_dir.glob("*.pcd") if p.is_file())

    # ── 持久化 ────────────────────────────────────────────
    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "folder": self.root.name,
            "created": self.created,
            "stage": self.stage,
            "stages": self.stages,
            "radar_height": self.radar_height,
            "radar_height_source": self.radar_height_source,
        }

    def save(self) -> None:
        if self.legacy:
            raise RuntimeError("旧格式项目只读，不能保存")
        self.root.mkdir(parents=True, exist_ok=True)
        tmp = self.project_file.with_suffix(".json.tmp")
        tmp.write_text(
            json.dumps(self.to_dict(), ensure_ascii=False, indent=2), encoding="utf-8"
        )
        tmp.replace(self.project_file)

    def mark_stage(self, stage: str, **details: Any) -> None:
        """记录某个阶段完成。"""
        if stage not in STAGE_ORDER:
            raise ValueError(f"未知阶段: {stage}")
        self.stages[stage] = {
            "done": True,
            "at": datetime.now().isoformat(timespec="seconds"),
            **details,
        }
        self.stage = stage
        self.save()

    def set_radar_height(self, height: float, *, source: str = "refined") -> None:
        """记录实测的雷达离地高度。

        由 ICP 精化后的 z 减去该处地面高度得到，比手动测量更准。
        """
        if not (0.0 <= height <= 2.0):
            raise ValueError(f"雷达高度不合理: {height}")
        self.radar_height = float(height)
        self.radar_height_source = source
        self.save()

    def summary(self) -> dict:
        stat = self.root.stat()
        preview_files = {}
        for stage in ((self.stage,) if self.legacy else STAGE_ORDER):
            path = self.stage_pcd(stage)
            if path is None:
                continue
            try:
                file_stat = path.stat()
            except FileNotFoundError:
                continue
            preview_files[stage] = {
                "file": path.relative_to(self.root).as_posix(),
                "revision": f"{file_stat.st_ino}:{file_stat.st_ctime_ns}:{file_stat.st_size}",
            }
        pcd = self.localization_pcd()
        return {
            "name": self.name,
            "folder": self.root.name,
            "directory_id": f"{stat.st_dev}:{stat.st_ino}",
            "created": self.created,
            "stage": self.stage,
            "legacy": self.legacy,
            "nav_ready": self.is_ready_for_nav(),
            "pcd": str(pcd) if pcd else None,
            "preview_files": preview_files,
            "radar_height": self.radar_height,
            "radar_height_source": self.radar_height_source,
        }


class ProjectStore:
    """扫描并管理 `maps/` 下的项目目录。"""

    def __init__(self, maps_root: Path):
        self.maps_root = Path(maps_root)

    # ── 读取 ──────────────────────────────────────────────
    def list(self) -> list[dict]:
        """列出全部项目摘要，新格式在前。"""
        if not self.maps_root.is_dir():
            return []
        projects: list[Project] = []
        for child in sorted(self.maps_root.iterdir()):
            if not child.is_dir():
                continue
            loaded = self._load_dir(child)
            if loaded is not None:
                projects.append(loaded)
        projects.sort(key=lambda p: (p.legacy, p.name))
        summaries = []
        for project in projects:
            try:
                summaries.append(project.summary())
            except FileNotFoundError:
                continue  # The folder may be renamed/deleted mid-scan.
        return summaries

    def get(self, name: str) -> Project:
        """按目录名或项目名取项目。"""
        try:
            children = list(self.maps_root.iterdir())
        except FileNotFoundError:
            children = []
        for child in children:
            if child.name == name and child.is_dir():
                project = self._load_dir(child)
                if project is not None:
                    return project
        # 也允许用当前显示名匹配
        for child in children:
            if not child.is_dir():
                continue
            project = self._load_dir(child)
            if project is not None and project.name == name:
                return project
        raise KeyError(f"找不到项目: {name}")

    def _load_dir(self, path: Path) -> Project | None:
        meta = path / "project.json"
        if meta.is_file():
            try:
                data = json.loads(meta.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                return None
            name = data.get("name") or path.name
            saved_folder = data.get("folder")
            if saved_folder is None:
                # Older manifests didn't store their folder. Recognize the names
                # generated by unique_name(), including its duplicate suffixes.
                matches = re.fullmatch(rf"\d{{4}}-\d{{2}}-\d{{2}}_{re.escape(slugify(name))}(?:_\d+)?", path.name)
                saved_folder = path.name if matches else ""
            project = Project(
                root=path,
                name=_FOLDER_DATE.sub("", name if saved_folder == path.name else path.name, count=1),
                created=data.get("created", ""),
                stage=data.get("stage", "raw"),
                stages=data.get("stages", {}),
                radar_height=float(data.get("radar_height", DEFAULT_RADAR_HEIGHT)),
                radar_height_source=str(data.get("radar_height_source", "default")),
                legacy=False,
            )
            project.stage = project.infer_disk_stage()
            return project
        if path.name.startswith(LEGACY_PREFIXES):
            stage = "bundle" if path.name.startswith("bundle_") else (
                "leveled" if path.name.startswith("leveled_") else
                "prepared" if path.name.startswith("prepared_") else "raw"
            )
            return Project(root=path, name=path.name, stage=stage, legacy=True)
        return None

    # ── 创建 ──────────────────────────────────────────────
    def unique_name(self, name: str) -> str:
        """`<日期>_<名称>`，重名追加 _2、_3。"""
        base = f"{_stamp()}_{slugify(name)}"
        candidate = base
        index = 2
        existing = {child.name for child in self.maps_root.iterdir()} if self.maps_root.is_dir() else set()
        while candidate in existing:
            candidate = f"{base}_{index}"
            index += 1
        return candidate

    def create(self, name: str) -> Project:
        self.maps_root.mkdir(parents=True, exist_ok=True)
        folder = self.unique_name(name)
        root = self.maps_root / folder
        project = Project(
            root=root,
            name=slugify(name),
            created=datetime.now().isoformat(timespec="seconds"),
            stage="raw",
            stages={},
            legacy=False,
        )
        for stage in STAGE_ORDER:
            project.dir_for(stage).mkdir(parents=True, exist_ok=True)
        project.save()
        return project

    # ── 归档 ──────────────────────────────────────────────
    def archive_raw(self, name: str, source_dir: Path) -> Project:
        """把建图原始输出搬进新项目的 01_raw/。"""
        project = self.create(name)
        source_dir = Path(source_dir)
        if source_dir.is_dir():
            for item in source_dir.iterdir():
                if item.is_file():
                    shutil.copy2(item, project.raw_dir / item.name)
        pcds = sorted(project.raw_dir.glob("*.pcd"))
        project.mark_stage("raw", files=[p.name for p in pcds])
        return project
