"""地面高度推断的测试。用合成点云，不依赖真实地图文件。"""

from __future__ import annotations

import unittest
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.maps.ground import MAX_LOCAL_DEVIATION, GroundSampler


def make_room(ground_z: float = 0.0, noise_below: int = 200,
              size: tuple[float, float] = (20.0, 20.0),
              step: float = 0.2) -> np.ndarray:
    """生成一块带噪点的地面。"""
    xs = np.arange(0.0, size[0], step)
    ys = np.arange(0.0, size[1], step)
    gx, gy = np.meshgrid(xs, ys)
    floor = np.column_stack([
        gx.ravel(), gy.ravel(),
        np.full(gx.size, ground_z) + np.random.default_rng(0).normal(0, 0.01, gx.size),
    ])
    if noise_below:
        rng = np.random.default_rng(1)
        noise = np.column_stack([
            rng.uniform(0, size[0], noise_below),
            rng.uniform(0, size[1], noise_below),
            rng.uniform(ground_z - 0.4, ground_z - 0.15, noise_below),
        ])
        floor = np.vstack([floor, noise])
    return floor


def add_table(points: np.ndarray, x: float, y: float,
              height: float = 0.9, half: float = 0.8) -> np.ndarray:
    """在 (x, y) 加一张只露出桌面的桌子（桌面下方没有地面点）。"""
    xs = np.arange(x - half, x + half, 0.1)
    ys = np.arange(y - half, y + half, 0.1)
    tx, ty = np.meshgrid(xs, ys)
    top = np.column_stack([tx.ravel(), ty.ravel(), np.full(tx.size, height)])
    # 去掉桌子下方的地面点，模拟遮挡
    inside = (
        (np.abs(points[:, 0] - x) < half) & (np.abs(points[:, 1] - y) < half)
        & (points[:, 2] < height - 0.1)
    )
    return np.vstack([points[~inside], top])


class GlobalGroundTests(unittest.TestCase):
    def test_finds_flat_floor(self):
        sampler = GroundSampler(make_room(ground_z=0.0))
        self.assertAlmostEqual(sampler.global_z, 0.0, delta=0.05)

    def test_ignores_points_below_floor(self):
        """地面下方的反射噪点不能被当成地面。"""
        sampler = GroundSampler(make_room(ground_z=0.0, noise_below=800))
        self.assertAlmostEqual(sampler.global_z, 0.0, delta=0.05)

    def test_lifted_floor(self):
        sampler = GroundSampler(make_room(ground_z=1.2, noise_below=100))
        self.assertAlmostEqual(sampler.global_z, 1.2, delta=0.05)

    def test_rejects_empty_cloud(self):
        with self.assertRaises(ValueError):
            GroundSampler(np.zeros((0, 3)))

    def test_rejects_wrong_shape(self):
        with self.assertRaises(ValueError):
            GroundSampler(np.zeros((10, 2)))

    def test_drops_non_finite_points(self):
        points = make_room()
        polluted = np.vstack([points, [[np.nan, 0, 0], [0, np.inf, 0]]])
        sampler = GroundSampler(polluted)
        self.assertAlmostEqual(sampler.global_z, 0.0, delta=0.05)


    def test_ceiling_with_more_points_is_not_ground(self):
        """天花板常常比地面点还多，不能只取最大峰。"""
        floor = make_room(ground_z=0.0, noise_below=50)
        # 天花板：3.7 m 高处铺得更密
        xs = np.arange(0.0, 20.0, 0.1)
        ys = np.arange(0.0, 20.0, 0.1)
        cx, cy = np.meshgrid(xs, ys)
        ceiling = np.column_stack([cx.ravel(), cy.ravel(), np.full(cx.size, 3.7)])
        self.assertGreater(len(ceiling), len(floor), "测试前提：天花板点数更多")

        sampler = GroundSampler(np.vstack([floor, ceiling]))
        self.assertAlmostEqual(sampler.global_z, 0.0, delta=0.08)


class LocalGroundTests(unittest.TestCase):
    def setUp(self):
        self.points = make_room(ground_z=0.0, noise_below=100)
        self.sampler = GroundSampler(self.points)

    def test_flat_area_matches_global(self):
        estimate = self.sampler.at(5.0, 5.0)
        self.assertTrue(estimate.reliable)
        self.assertEqual(estimate.source, "local")
        self.assertAlmostEqual(estimate.z, 0.0, delta=0.05)

    def test_empty_area_falls_back_to_global(self):
        estimate = self.sampler.at(500.0, 500.0)
        self.assertFalse(estimate.reliable)
        self.assertEqual(estimate.source, "global")
        self.assertAlmostEqual(estimate.z, self.sampler.global_z, delta=1e-6)

    def test_table_is_not_mistaken_for_floor(self):
        """桌面比地面高 0.9 m，不能当作该处地面。"""
        points = add_table(self.points, x=10.0, y=10.0, height=0.9)
        sampler = GroundSampler(points)
        estimate = sampler.at(10.0, 10.0)
        self.assertEqual(estimate.source, "global")
        self.assertAlmostEqual(estimate.z, sampler.global_z, delta=1e-6)
        self.assertGreater(abs(estimate.z - 0.9), MAX_LOCAL_DEVIATION,
                           "返回的应是地面高度，不是 0.9 m 的桌面")
        self.assertFalse(estimate.reliable, "桌面位置应标为不可靠")


class RadarHeightTests(unittest.TestCase):
    def setUp(self):
        self.sampler = GroundSampler(make_room(ground_z=0.0))

    def test_resolve_z_adds_install_height(self):
        z = self.sampler.resolve_z(5.0, 5.0, radar_height=0.35)
        self.assertAlmostEqual(z, 0.35, delta=0.06)

    def test_back_compute_radar_height(self):
        """由一次收敛后的位姿反算安装高度。"""
        height = self.sampler.radar_height_for(5.0, 5.0, pose_z=0.42)
        self.assertIsNotNone(height)
        self.assertAlmostEqual(height, 0.42, delta=0.06)

    def test_back_compute_returns_none_when_unreliable(self):
        """局部无地面点时不能反算，避免把桌面高度当基准。"""
        self.assertIsNone(self.sampler.radar_height_for(500.0, 500.0, pose_z=0.4))

    def test_back_compute_rejects_absurd_height(self):
        self.assertIsNone(self.sampler.radar_height_for(5.0, 5.0, pose_z=50.0))

    def test_lifted_floor_shifts_resolved_z(self):
        sampler = GroundSampler(make_room(ground_z=1.2, noise_below=100))
        z = sampler.resolve_z(5.0, 5.0, radar_height=0.35)
        self.assertAlmostEqual(z, 1.55, delta=0.08)


if __name__ == "__main__":
    unittest.main()
