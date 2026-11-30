"""命名点位：把「这张地图上的一个已知位置」保存下来复用。

用途有两处，共用一份数据：
- 定位启动初值（避免每次手点，精度直接决定 ICP 能否收敛）
- 导航目标点

关键设计：不要把手点的坐标当最终值。手点只有屏幕像素级精度（约 ±20 cm），
正确做法是先粗标，等机器人真的停在那里跑一次 ICP，再把**收敛后的位姿**写回。
这样点位精度等于配准精度，而不是鼠标精度。
"""

from __future__ import annotations

import hashlib
import json
import math
import shutil
from dataclasses import asdict, dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any

SCHEMA_VERSION = 1

#: 位姿来源，用于前端提示可信度
SOURCE_MANUAL = "manual"        # 手点，误差约 ±20 cm
SOURCE_REFINED = "refined"      # ICP 精化后回写，厘米级
SOURCE_COLLECTED = "collected"  # 现场采集（后续）

VALID_SOURCES = (SOURCE_MANUAL, SOURCE_REFINED, SOURCE_COLLECTED)


def _now() -> str:
    return datetime.now().isoformat(timespec="seconds")


def make_id(name: str, existing: set[str]) -> str:
    """生成稳定、可读、不重复的 id。"""
    base = "".join(ch if ch.isalnum() else "-" for ch in name.strip().lower())
    base = "-".join(filter(None, base.split("-"))) or "pose"
    if base not in existing:
        return base
    index = 2
    while f"{base}-{index}" in existing:
        index += 1
    return f"{base}-{index}"


@dataclass
class NamedPose:
    """地图坐标系下的一个命名位姿。"""

    id: str
    name: str
    x: float
    y: float
    z: float = float("nan")
    """手标时未知，精化后由 ICP 结果填充。"""

    yaw: float = 0.0
    roll: float = 0.0
    pitch: float = 0.0
    source: str = SOURCE_MANUAL
    fitness: float | None = None
    created: str = field(default_factory=_now)
    notes: str = ""

    def __post_init__(self) -> None:
        if self.source not in VALID_SOURCES:
            raise ValueError(f"未知来源: {self.source}")
        if not self.name.strip():
            raise ValueError("点位名称不能为空")
        for axis, value in (("x", self.x), ("y", self.y)):
            if not math.isfinite(value):
                raise ValueError(f"{axis} 必须是有限数值")

    @property
    def has_full_pose(self) -> bool:
        """z 是否已知。手标点通常为 False。"""
        return math.isfinite(self.z)

    def to_dict(self) -> dict:
        data = asdict(self)
        # NaN 不是合法 JSON，序列化时转成 null
        if not self.has_full_pose:
            data["z"] = None
        return data

    @classmethod
    def from_dict(cls, data: dict) -> NamedPose:
        z = data.get("z")
        return cls(
            id=str(data["id"]),
            name=str(data["name"]),
            x=float(data["x"]),
            y=float(data["y"]),
            z=float(z) if z is not None else float("nan"),
            yaw=float(data.get("yaw", 0.0)),
            roll=float(data.get("roll", 0.0)),
            pitch=float(data.get("pitch", 0.0)),
            source=str(data.get("source", SOURCE_MANUAL)),
            fitness=data.get("fitness"),
            created=str(data.get("created", "")),
            notes=str(data.get("notes", "")),
        )

    def apply_refinement(self, x: float, y: float, z: float, yaw: float,
                         roll: float, pitch: float, fitness: float | None = None) -> None:
        """用 ICP 结果覆盖位姿，并把来源升级为 refined。"""
        self.x, self.y, self.z = float(x), float(y), float(z)
        self.yaw, self.roll, self.pitch = float(yaw), float(roll), float(pitch)
        self.source = SOURCE_REFINED
        if fitness is not None:
            self.fitness = float(fitness)


@dataclass
class PoseFile:
    version: int
    map_file: str
    map_sha256: str
    map_frame: str
    poses: list[NamedPose]

    def to_dict(self) -> dict:
        return {
            "version": self.version,
            "map_file": self.map_file,
            "map_sha256": self.map_sha256,
            "map_frame": self.map_frame,
            "poses": [p.to_dict() for p in self.poses],
        }


def sha256_of(path: Path, *, chunk: int = 1 << 20) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        while block := handle.read(chunk):
            digest.update(block)
    return digest.hexdigest()


class PoseStore:
    """读写某个项目 `04_bundle/poses.json`。

    点位与地图强相关：换图即失效。读时校验地图 sha256，不一致就把 `stale`
    标出来交给前端决定，而不是直接丢弃数据。
    """

    def __init__(self, poses_file: Path, map_pcd: Path | None, map_frame: str = "map"):
        self.poses_file = Path(poses_file)
        self.map_pcd = Path(map_pcd) if map_pcd else None
        self.map_frame = map_frame

    # ── 读 ────────────────────────────────────────────────
    def load(self) -> PoseFile:
        if not self.poses_file.is_file():
            return PoseFile(
                version=SCHEMA_VERSION,
                map_file=self.map_pcd.name if self.map_pcd else "",
                map_sha256=self._map_sha256(),
                map_frame=self.map_frame,
                poses=[],
            )
        try:
            raw = json.loads(self.poses_file.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as exc:
            raise ValueError(f"点位文件损坏: {self.poses_file} ({exc})") from exc

        poses: list[NamedPose] = []
        for item in raw.get("poses", []):
            try:
                poses.append(NamedPose.from_dict(item))
            except (KeyError, TypeError, ValueError):
                continue  # 单条损坏不影响其它点位
        return PoseFile(
            version=int(raw.get("version", SCHEMA_VERSION)),
            map_file=str(raw.get("map_file", "")),
            map_sha256=str(raw.get("map_sha256", "")),
            map_frame=str(raw.get("map_frame", "map")),
            poses=poses,
        )

    def list(self) -> list[NamedPose]:
        return self.load().poses

    def get(self, pose_id: str) -> NamedPose:
        for pose in self.load().poses:
            if pose.id == pose_id:
                return pose
        raise KeyError(f"找不到点位: {pose_id}")

    def is_stale(self) -> bool:
        """点位记录的地图与当前地图不一致。"""
        data = self.load()
        if not data.map_sha256:
            return False          # 老文件没有校验值，按可用处理
        return data.map_sha256 != self._map_sha256()

    # ── 写 ────────────────────────────────────────────────
    def add(self, name: str, x: float, y: float,
            z: float = float("nan"), yaw: float = 0.0,
            roll: float = 0.0, pitch: float = 0.0,
            source: str = SOURCE_MANUAL, notes: str = "") -> NamedPose:
        data = self.load()
        pose = NamedPose(
            id=make_id(name, {p.id for p in data.poses}),
            name=name,
            x=x, y=y, z=z, yaw=yaw, roll=roll, pitch=pitch,
            source=source, notes=notes,
        )
        data.poses.append(pose)
        self._write(data)
        return pose

    def update(self, pose_id: str, **fields: Any) -> NamedPose:
        data = self.load()
        for index, pose in enumerate(data.poses):
            if pose.id != pose_id:
                continue
            merged = pose.to_dict()
            merged.update({k: v for k, v in fields.items() if k in merged and k != "id"})
            # name 为空时保留原值
            if not str(merged.get("name", "")).strip():
                merged["name"] = pose.name
            data.poses[index] = NamedPose.from_dict(merged)
            self._write(data)
            return data.poses[index]
        raise KeyError(f"找不到点位: {pose_id}")

    def refine(self, pose_id: str, x: float, y: float, z: float,
               yaw: float, roll: float = 0.0, pitch: float = 0.0,
               fitness: float | None = None) -> NamedPose:
        data = self.load()
        for pose in data.poses:
            if pose.id == pose_id:
                pose.apply_refinement(x, y, z, yaw, roll, pitch, fitness)
                self._write(data)
                return pose
        raise KeyError(f"找不到点位: {pose_id}")

    def remove(self, pose_id: str) -> None:
        data = self.load()
        remaining = [p for p in data.poses if p.id != pose_id]
        if len(remaining) == len(data.poses):
            raise KeyError(f"找不到点位: {pose_id}")
        data.poses = remaining
        self._write(data)

    # ── 内部 ──────────────────────────────────────────────
    def _write(self, data: PoseFile) -> None:
        self.poses_file.parent.mkdir(parents=True, exist_ok=True)
        if self.poses_file.is_file():
            shutil.copy2(self.poses_file, self.poses_file.with_suffix(".json.bak"))
        data.map_sha256 = self._map_sha256()
        data.map_file = self.map_pcd.name if self.map_pcd else data.map_file
        tmp = self.poses_file.with_suffix(".json.tmp")
        tmp.write_text(
            json.dumps(data.to_dict(), ensure_ascii=False, indent=2), encoding="utf-8"
        )
        tmp.replace(self.poses_file)

    def _map_sha256(self) -> str:
        if self.map_pcd is None or not self.map_pcd.is_file():
            return ""
        return sha256_of(self.map_pcd)
