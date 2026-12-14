"""地图项目目录的测试。不启动 ROS、不接触真实地图数据。"""

from __future__ import annotations

import json
import tempfile
import time
import unittest
from pathlib import Path

import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.maps.project import ProjectStore, slugify


def complete_bundle(directory):
    (directory / "localization.pcd").write_bytes(b"dummy")
    (directory / "bundle.json").write_text('{"robot_radius": 0.25}')
    nav = directory / "navigation"
    nav.mkdir()
    for name in ("meta.yaml", "octomap_msg.npz", "layers.npz"):
        (nav / name).touch()


class SlugTests(unittest.TestCase):
    def test_keeps_chinese_and_strips_junk(self):
        self.assertEqual(slugify("门厅"), "门厅")
        self.assertEqual(slugify("  三层 走廊  "), "三层_走廊")
        self.assertEqual(slugify("a/b:c"), "a_b_c")

    def test_empty_becomes_default(self):
        self.assertEqual(slugify("   "), "未命名")
        self.assertEqual(slugify("///"), "未命名")


class CreateProjectTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_creates_all_stage_dirs(self):
        project = self.store.create("门厅")
        for name in ("01_raw", "02_prepared", "03_leveled", "04_bundle"):
            self.assertTrue((project.root / name).is_dir(), name)
        self.assertTrue(project.project_file.is_file())

    def test_folder_name_has_date_prefix(self):
        project = self.store.create("门厅")
        self.assertRegex(project.root.name, r"^\d{4}-\d{2}-\d{2}_门厅$")

    def test_duplicate_name_gets_suffix(self):
        a = self.store.create("门厅")
        # 保证两次调用落在同一秒，仍必须区分
        b = self.store.create("门厅")
        self.assertNotEqual(a.root.name, b.root.name)
        self.assertTrue(b.root.name.endswith("_2"))

    def test_project_json_round_trip(self):
        project = self.store.create("实验室")
        (project.prepared_dir / "prepared.pcd").write_bytes(b"dummy")
        project.mark_stage("prepared", voxel=0.05)

        again = self.store.get(project.root.name)
        self.assertEqual(again.name, "实验室")
        self.assertEqual(again.stage, "prepared")
        self.assertEqual(again.stages["prepared"]["voxel"], 0.05)
        self.assertFalse(again.legacy)

    def test_mark_stage_rejects_unknown(self):
        project = self.store.create("x")
        with self.assertRaises(ValueError):
            project.mark_stage("nonsense")


class LegacyCompatTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def _make_legacy(self, name: str, with_pcd: bool = True):
        directory = self.root / name
        directory.mkdir()
        if with_pcd:
            (directory / "localization.pcd").write_bytes(b"dummy")
        return directory

    def test_legacy_dirs_are_listed_readonly(self):
        complete_bundle(self._make_legacy("bundle_20261113_161758_537643"))
        items = self.store.list()
        self.assertEqual(len(items), 1)
        self.assertTrue(items[0]["legacy"])
        self.assertTrue(items[0]["nav_ready"])

    def test_legacy_project_cannot_save(self):
        self._make_legacy("bundle_20260101_000000_000000")
        project = self.store.get("bundle_20260101_000000_000000")
        with self.assertRaises(RuntimeError):
            project.save()

    def test_unknown_dirs_are_ignored(self):
        (self.root / "random_folder").mkdir()
        self.assertEqual(self.store.list(), [])

    def test_mixed_listing_puts_new_projects_first(self):
        self._make_legacy("bundle_20260101_000000_000000")
        self.store.create("门厅")
        items = self.store.list()
        self.assertEqual(len(items), 2)
        self.assertFalse(items[0]["legacy"])
        self.assertTrue(items[1]["legacy"])

    def test_legacy_without_pcd_is_not_nav_ready(self):
        self._make_legacy("leveled_20260101_000000_000000", with_pcd=False)
        items = self.store.list()
        self.assertFalse(items[0]["nav_ready"])

    def test_legacy_stage_inferred_from_prefix(self):
        for prefix, stage in (("bundle_", "bundle"), ("leveled_", "leveled"),
                              ("prepared_", "prepared"), ("fastlio_", "raw")):
            with self.subTest(prefix=prefix):
                directory = self.root / f"{prefix}20260101_000000_000000"
                directory.mkdir(exist_ok=True)
                project = self.store.get(directory.name)
                self.assertEqual(project.stage, stage)


class PosesPathTests(unittest.TestCase):
    """点位文件位置：新项目在 04_bundle，旧项目在自己的根目录。"""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_new_project_poses_in_bundle(self):
        project = self.store.create("门厅")
        self.assertEqual(project.poses_file.parent, project.bundle_dir)

    def test_legacy_project_poses_at_root(self):
        legacy = self.root / "bundle_20260101_000000_000000"
        legacy.mkdir()
        (legacy / "localization.pcd").write_bytes(b"x")
        project = self.store.get(legacy.name)
        self.assertEqual(project.poses_file, legacy / "poses.json")

    def test_legacy_poses_store_does_not_create_subdirs(self):
        legacy = self.root / "bundle_20260101_000000_000001"
        legacy.mkdir()
        (legacy / "localization.pcd").write_bytes(b"x")
        project = self.store.get(legacy.name)
        project.poses_store().add("门厅", x=0, y=0)
        self.assertTrue((legacy / "poses.json").is_file())
        self.assertFalse((legacy / "04_bundle").exists())


class ReadinessTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.store = ProjectStore(self.root)

    def tearDown(self):
        self.tmp.cleanup()

    def test_new_project_not_nav_ready_until_bundle(self):
        project = self.store.create("门厅")
        self.assertFalse(project.is_ready_for_nav())

        complete_bundle(project.bundle_dir)
        project.mark_stage("bundle")
        self.assertTrue(project.is_ready_for_nav())

    def test_directory_rename_keeps_identity_and_updates_display_name(self):
        project = self.store.create("原名")
        old = self.store.list()[0]
        folder = project.root.rename(self.root / "2026-12-09_4楼")
        current = self.store.list()[0]
        self.assertEqual(current["directory_id"], old["directory_id"])
        self.assertEqual((current["name"], current["folder"]), ("4楼", folder.name))
        self.assertEqual(self.store.get(folder.name).name, "4楼")
        self.assertEqual(self.store.get("4楼").root, folder)
        folder.rename(self.root / "手动改名")
        self.assertEqual(self.store.list()[0]["name"], "手动改名")

    def test_rolls_back_to_last_available_product_without_rewriting_metadata(self):
        project = self.store.create("3楼")
        raw = project.raw_dir / "scans.pcd"
        raw.write_bytes(b"raw")
        prepared = project.prepared_dir / "prepared.pcd"
        prepared.write_bytes(b"prepared")
        project.mark_stage("prepared")
        renamed = prepared.rename(project.prepared_dir / "外部改名.pcd")
        preview = self.store.list()[0]["preview_files"]["prepared"]
        self.assertEqual(preview["file"], "02_prepared/外部改名.pcd")
        renamed.unlink()
        self.assertEqual(self.store.list()[0]["stage"], "raw")
        self.assertEqual(json.loads(project.project_file.read_text())["stage"], "prepared")
        raw.unlink()
        self.assertEqual(self.store.list()[0]["stage"], "empty")

    def test_incomplete_bundle_falls_back_to_leveled(self):
        project = self.store.create("楼道")
        (project.leveled_dir / "localization.pcd").write_bytes(b"leveled")
        complete_bundle(project.bundle_dir)
        self.assertTrue(self.store.list()[0]["nav_ready"])
        (project.bundle_dir / "navigation" / "layers.npz").unlink()
        current = self.store.list()[0]
        self.assertFalse(current["nav_ready"])
        self.assertEqual(current["stage"], "leveled")

    def test_missing_project_raises(self):
        with self.assertRaises(KeyError):
            self.store.get("不存在的项目")


if __name__ == "__main__":
    unittest.main()
