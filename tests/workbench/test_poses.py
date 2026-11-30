"""命名点位的测试。不启动 ROS。"""

from __future__ import annotations

import json
import math
import tempfile
import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.poses.store import (
    NamedPose,
    PoseStore,
    SOURCE_MANUAL,
    SOURCE_REFINED,
    make_id,
)


def _setup_map(root: Path, content: bytes = b"fake-pcd-data") -> Path:
    pcd = root / "localization.pcd"
    pcd.write_bytes(content)
    return pcd


class IdTests(unittest.TestCase):
    def test_ascii_name(self):
        self.assertEqual(make_id("hall", set()), "hall")

    def test_spaces_and_symbols(self):
        self.assertEqual(make_id("Main Door!", set()), "main-door")

    def test_collision_gets_suffix(self):
        self.assertEqual(make_id("hall", {"hall"}), "hall-2")
        self.assertEqual(make_id("hall", {"hall", "hall-2"}), "hall-3")

    def test_empty_name_falls_back(self):
        self.assertEqual(make_id("!!!", set()), "pose")


class PoseValidationTests(unittest.TestCase):
    def test_rejects_empty_name(self):
        with self.assertRaises(ValueError):
            NamedPose(id="a", name="  ", x=0, y=0)

    def test_rejects_non_finite_xy(self):
        with self.assertRaises(ValueError):
            NamedPose(id="a", name="x", x=float("nan"), y=0)
        with self.assertRaises(ValueError):
            NamedPose(id="a", name="x", x=0, y=float("inf"))

    def test_z_may_be_unknown(self):
        pose = NamedPose(id="a", name="x", x=1, y=2)
        self.assertFalse(pose.has_full_pose)
        self.assertIsNone(pose.to_dict()["z"])

    def test_rejects_unknown_source(self):
        with self.assertRaises(ValueError):
            NamedPose(id="a", name="x", x=0, y=0, source="bogus")


class StoreBasicsTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.pcd = _setup_map(self.root)
        self.store = PoseStore(self.root / "poses.json", self.pcd)

    def tearDown(self):
        self.tmp.cleanup()

    def test_empty_when_missing(self):
        self.assertEqual(self.store.list(), [])

    def test_add_and_list(self):
        pose = self.store.add("门厅", x=1.0, y=2.0, yaw=1.57)
        self.assertEqual(pose.source, SOURCE_MANUAL)
        listed = self.store.list()
        self.assertEqual(len(listed), 1)
        self.assertEqual(listed[0].name, "门厅")
        self.assertAlmostEqual(listed[0].yaw, 1.57)

    def test_add_persists_to_disk(self):
        self.store.add("门厅", x=1.0, y=2.0)
        raw = json.loads((self.root / "poses.json").read_text(encoding="utf-8"))
        self.assertEqual(raw["version"], 1)
        self.assertEqual(len(raw["poses"]), 1)
        self.assertEqual(raw["poses"][0]["name"], "门厅")

    def test_duplicate_names_get_distinct_ids(self):
        a = self.store.add("门厅", x=0, y=0)
        b = self.store.add("门厅", x=1, y=1)
        self.assertNotEqual(a.id, b.id)

    def test_update_fields(self):
        pose = self.store.add("门厅", x=0, y=0)
        updated = self.store.update(pose.id, name="新门厅", notes="备注")
        self.assertEqual(updated.name, "新门厅")
        self.assertEqual(updated.notes, "备注")

    def test_update_keeps_name_when_blank(self):
        pose = self.store.add("门厅", x=0, y=0)
        updated = self.store.update(pose.id, name="   ")
        self.assertEqual(updated.name, "门厅")

    def test_remove(self):
        pose = self.store.add("门厅", x=0, y=0)
        self.store.remove(pose.id)
        self.assertEqual(self.store.list(), [])

    def test_remove_missing_raises(self):
        with self.assertRaises(KeyError):
            self.store.remove("nope")

    def test_get_missing_raises(self):
        with self.assertRaises(KeyError):
            self.store.get("nope")

    def test_backup_created_on_rewrite(self):
        self.store.add("a", x=0, y=0)
        self.store.add("b", x=1, y=1)
        self.assertTrue((self.root / "poses.json.bak").is_file())


class RefineTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.pcd = _setup_map(self.root)
        self.store = PoseStore(self.root / "poses.json", self.pcd)

    def tearDown(self):
        self.tmp.cleanup()

    def test_refine_fills_z_and_upgrades_source(self):
        pose = self.store.add("门厅", x=5.0, y=2.0)     # 手标，z 未知
        self.assertFalse(pose.has_full_pose)

        refined = self.store.refine(
            pose.id, x=3.002, y=-1.348, z=0.42,
            yaw=1.5709, roll=0.001, pitch=-0.002, fitness=0.92,
        )
        self.assertTrue(refined.has_full_pose)
        self.assertEqual(refined.source, SOURCE_REFINED)
        self.assertAlmostEqual(refined.x, 3.002, places=3)
        self.assertAlmostEqual(refined.z, 0.42, places=3)
        self.assertAlmostEqual(refined.fitness, 0.92)

    def test_refine_persists(self):
        pose = self.store.add("门厅", x=0, y=0)
        self.store.refine(pose.id, x=1, y=2, z=3, yaw=0.5)
        reloaded = self.store.get(pose.id)
        self.assertEqual(reloaded.source, SOURCE_REFINED)
        self.assertAlmostEqual(reloaded.z, 3.0)

    def test_refine_missing_raises(self):
        with self.assertRaises(KeyError):
            self.store.refine("nope", x=0, y=0, z=0, yaw=0)


class StaleDetectionTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.pcd = _setup_map(self.root, b"version-one")
        self.store = PoseStore(self.root / "poses.json", self.pcd)

    def tearDown(self):
        self.tmp.cleanup()

    def test_not_stale_initially(self):
        self.store.add("a", x=0, y=0)
        self.assertFalse(self.store.is_stale())

    def test_stale_after_map_replaced(self):
        self.store.add("a", x=0, y=0)
        self.pcd.write_bytes(b"version-two")
        self.assertTrue(self.store.is_stale())

    def test_missing_map_marks_poses_stale(self):
        """地图没了，点位记录的 sha256 自然对不上，应当判为过期。"""
        self.store.add("a", x=0, y=0)
        self.pcd.unlink()
        self.assertTrue(self.store.is_stale())

    def test_file_without_sha_is_not_stale(self):
        """老文件没有校验值时按可用处理，不误报过期。"""
        (self.root / "poses.json").write_text(json.dumps({
            "version": 1,
            "map_file": "localization.pcd",
            "map_sha256": "",
            "poses": [{"id": "a", "name": "旧点位", "x": 0, "y": 0}],
        }), encoding="utf-8")
        self.assertFalse(self.store.is_stale())


class CorruptFileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.pcd = _setup_map(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_broken_json_raises(self):
        (self.root / "poses.json").write_text("{not json", encoding="utf-8")
        store = PoseStore(self.root / "poses.json", self.pcd)
        with self.assertRaises(ValueError):
            store.load()

    def test_single_bad_entry_is_skipped(self):
        (self.root / "poses.json").write_text(json.dumps({
            "version": 1,
            "poses": [
                {"id": "ok", "name": "好点位", "x": 1, "y": 2},
                {"id": "bad", "name": "", "x": 0, "y": 0},
            ],
        }), encoding="utf-8")
        store = PoseStore(self.root / "poses.json", self.pcd)
        poses = store.list()
        self.assertEqual([p.id for p in poses], ["ok"])


if __name__ == "__main__":
    unittest.main()
