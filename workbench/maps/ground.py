"""从地图推断某个 (x, y) 处的地面高度。

启动定位时需要给出初始 z。用户手填既麻烦又容易错，而且雷达装在机器狗上，
z 必然是「地面高度 + 安装高度」而不是 0。这里把地面高度自动算出来。

关键难点：局部最低点不一定是地面。桌面上方的点云可能比地面还"稀疏"，
而 5% 分位数在只有桌面没有地面的位置会直接给出桌面高度。因此每个结果
都要和全局地面基准比对，偏离太多就退回全局值。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

#: 局部地面与全局基准允许的最大偏差（米）。超过就认为该处没有地面点，
#: 例如桌子底下被遮挡、点云只有桌面。
MAX_LOCAL_DEVIATION = 0.30

#: 判定地面用的低分位数。取 5% 而不是 0%，避开零星空噪点。
GROUND_PERCENTILE = 5.0

#: 直方图分桶宽度（米）。地面是点最密集的一层，用主峰定位比取最低值稳。
GROUND_BIN = 0.05

#: 一个桶要算「密集层」至少得占全图点数的比例。
#: 地面、天花板往往都是密集层，靠这个筛掉零散噪点。
GROUND_DENSE_RATIO = 0.03

#: 主峰下方允许纳入统计的范围（米）。地面下方偶有反射噪点，不能算进去。
GROUND_FLOOR_MARGIN = 0.08


@dataclass(frozen=True)
class GroundEstimate:
    z: float
    """地面高度（米）。"""

    source: str
    """global（来自全局基准）或 local（来自局部采样）。"""

    sample_count: int
    """参与估计的点数，供调用方判断可信度。"""

    reliable: bool
    """样本足够且与全局基准一致。"""


class GroundSampler:
    """对已加载的点云做地面高度查询。"""

    def __init__(self, points: np.ndarray):
        if points.ndim != 2 or points.shape[1] < 3:
            raise ValueError("点云应为 (N, 3+) 数组")
        finite = np.isfinite(points[:, :3]).all(axis=1)
        self._points = points[finite][:, :3]
        if len(self._points) == 0:
            raise ValueError("点云为空")
        self._global_z = self._compute_global_ground()

    @classmethod
    def from_pcd(cls, path: Path) -> GroundSampler:
        import open3d as o3d  # noqa: PLC0415 - 只有需要时才加载

        cloud = o3d.io.read_point_cloud(str(path))
        return cls(np.asarray(cloud.points))

    @property
    def global_z(self) -> float:
        """全图地面基准高度。地图已找平的话通常接近 0。"""
        return self._global_z

    def _compute_global_ground(self) -> float:
        """取全图**最低的密集层**作为地面基准。

        两个坑都要避开：
        - 地面下方有雷达反射噪点（本图 z<-0.1 处约 1500 个，占 0.4%）
        - 天花板通常比地面点还多（本图 z≈3.71 处 9.4 万点 vs 地面 4 万点），
          只取最大峰会把天花板当成地面
        因此先筛出「达到密集门槛」的桶，再取其中**最低**的那个。
        """
        z = self._points[:, 2]
        lo, hi = float(z.min()), float(z.max())
        if hi - lo < GROUND_BIN:
            return float(np.median(z))

        counts, edges = np.histogram(z, bins=np.arange(lo, hi + GROUND_BIN, GROUND_BIN))
        threshold = max(len(z) * GROUND_DENSE_RATIO, 50)
        dense = np.flatnonzero(counts >= threshold)
        if len(dense) == 0:
            return float(np.percentile(z, GROUND_PERCENTILE))

        peak = int(dense[0])
        band = self._points[(z >= edges[peak]) & (z < edges[peak + 1])]
        if len(band) < 50:
            band = self._points
        return float(np.median(band[:, 2]))

    def at(self, x: float, y: float, radius: float = 1.0,
           min_samples: int = 30) -> GroundEstimate:
        """查询 (x, y) 附近的地面高度。"""
        distances = np.hypot(self._points[:, 0] - x, self._points[:, 1] - y)
        near = self._points[distances < radius]

        if len(near) < min_samples:
            return GroundEstimate(
                z=self._global_z, source="global",
                sample_count=int(len(near)), reliable=False,
            )

        local_z = float(np.percentile(near[:, 2], GROUND_PERCENTILE))
        if abs(local_z - self._global_z) > MAX_LOCAL_DEVIATION:
            # 局部没有地面点（只有桌面、货架等），退回全局基准
            return GroundEstimate(
                z=self._global_z, source="global",
                sample_count=int(len(near)), reliable=False,
            )
        return GroundEstimate(
            z=local_z, source="local",
            sample_count=int(len(near)), reliable=True,
        )

    def radar_height_for(self, x: float, y: float, pose_z: float,
                         radius: float = 1.0) -> float | None:
        """由一次已收敛的位姿反算雷达离地高度。

        仅在局部地面估计可靠时返回，否则返回 None 让调用方保持原值。
        """
        estimate = self.at(x, y, radius=radius)
        if not estimate.reliable:
            return None
        height = float(pose_z) - estimate.z
        if not math.isfinite(height) or not (0.0 <= height <= 2.0):
            return None
        return height

    def resolve_z(self, x: float, y: float, radar_height: float,
                  radius: float = 1.0) -> float:
        """启动定位时的初始 z = 地面高度 + 雷达安装高度。"""
        return self.at(x, y, radius=radius).z + radar_height
