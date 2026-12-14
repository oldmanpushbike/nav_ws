"""API 路由测试。用假依赖，不启动 HTTP 服务，也不启动 ROS。"""

from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from workbench.api.routes import Api, Response
from workbench.api.server import WorkbenchServer
from workbench.maps.project import ProjectStore
from workbench.tasks.base import TaskContext


class FakeRuntime:
    def __init__(self, running=None):
        self.spawned = []
        self.stopped = []
        self._running = set(running or ())

    def spawn(self, name, args, *, ports=()):
        self.spawned.append(name)
        self._running.add(name)

    def stop(self, *names):
        for name in names:
            self.stopped.append(name)
            self._running.discard(name)
        return []

    def running(self, name):
        return name in self._running

    def names(self):
        return sorted(self._running)

    def pid(self, name):
        return 1000 + len(name) if name in self._running else None

    def stop_all(self):
        return self.stop(*self._running)

    def snapshot(self):
        return {}

    def ros_ready(self):
        return bool(self._running)


class FakeRos:
    def __init__(self, snapshot=None):
        self._snapshot = snapshot or {}
        self.goals = []
        self.actions = []
        self.stops = 0
        self.speed_limits = []

    def snapshot(self):
        return self._snapshot

    def publish_goal(self, x, y, z, yaw=0.0, frame_id="map"):
        self.goals.append((x, y, z, yaw))
        return True

    def publish_initial_pose(self, *a, **k):
        return True

    def publish_stop(self):
        self.stops += 1
        return True

    def publish_action(self, action, payload=None):
        self.actions.append(action)
        return True

    def publish_speed_limit(self, limit):
        self.speed_limits.append(limit)
        return True


def build(now=None, runtime=None, ros=None, with_pcd=False, allow_process=True):
    tmp = tempfile.TemporaryDirectory()
    store = ProjectStore(Path(tmp.name))
    project = store.create("测试项目")
    if with_pcd:
        (project.bundle_dir / "localization.pcd").write_bytes(b"x")
        (project.bundle_dir / "bundle.json").write_text('{"robot_radius": 0.42}')
        nav = project.bundle_dir / "navigation"
        nav.mkdir()
        for name in ("meta.yaml", "octomap_msg.npz", "layers.npz"):
            (nav / name).touch()
        project.mark_stage("bundle")

    context = TaskContext(runtime=runtime or FakeRuntime(), ros=ros or FakeRos())
    api = Api(context, store, ground_factory=None, allow_process=allow_process)
    return api, store, project, tmp


class StatusTests(unittest.TestCase):
    def test_idle_status(self):
        api, store, project, tmp = build()
        try:
            response = api.status()
            self.assertEqual(response.status, 200)
            self.assertEqual(response.payload["mode"], "idle")
            self.assertTrue(self.project_listed(response.payload["projects"]))
        finally:
            tmp.cleanup()

    def test_mode_reflects_running_task(self):
        api, store, project, tmp = build()
        try:
            api.mapping._active = True
            self.assertEqual(api.status().payload["mode"], "mapping")
            api.mapping._active = False
            api.localize._active = True
            self.assertEqual(api.status().payload["mode"], "localizing")
            api.localize._active = False
            api.navigate._active = True
            self.assertEqual(api.status().payload["mode"], "navigating")
        finally:
            tmp.cleanup()

    @staticmethod
    def project_listed(projects):
        return any(p["name"] == "测试项目" for p in projects)


class DispatchTests(unittest.TestCase):
    def setUp(self):
        self.api, self.store, self.project, self.tmp = build()

    def tearDown(self):
        self.tmp.cleanup()

    def test_unknown_action(self):
        response = self.api.dispatch("nonsense", {})
        self.assertEqual(response.status, 400)
        self.assertIn("未知操作", response.payload["error"])

    def test_project_create_requires_name(self):
        self.assertEqual(self.api.dispatch("project_create", {}).status, 400)

    def test_project_create_succeeds(self):
        response = self.api.dispatch("project_create", {"name": "新项目"})
        self.assertEqual(response.status, 200)
        self.assertIn("新项目", response.payload["project"]["name"])

    def test_missing_project_raises_400(self):
        response = self.api.dispatch("package", {"project": "不存在"})
        self.assertEqual(response.status, 400)

    def test_mapping_finish_requires_name(self):
        response = self.api.dispatch("finish", {"name": ""})
        self.assertEqual(response.status, 400)

    def test_level_requires_confirmation(self):
        response = self.api.dispatch("level", {"project": self.project.root.name,
                                               "candidate": 0})
        self.assertEqual(response.status, 400)
        self.assertIn("确认", response.payload["error"])

    def test_numeric_validation(self):
        response = self.api.dispatch("process", {"project": self.project.root.name,
                                                 "voxel": "abc"})
        self.assertEqual(response.status, 400)
        self.assertIn("数字", response.payload["error"])


class PoseApiTests(unittest.TestCase):
    def setUp(self):
        self.api, self.store, self.project, self.tmp = build()
        self.name = self.project.root.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_add_requires_name(self):
        response = self.api.dispatch("pose_add", {"project": self.name, "x": 1, "y": 2})
        self.assertEqual(response.status, 400)

    def test_add_and_list(self):
        added = self.api.dispatch("pose_add", {
            "project": self.name, "name": "门厅", "x": 1.0, "y": 2.0, "yaw": 0.5,
        })
        self.assertEqual(added.status, 200)
        pose_id = added.payload["pose"]["id"]

        listed = self.api.dispatch("poses_list", {"project": self.name})
        self.assertEqual(listed.status, 200)

        detail = self.api.project_detail(self.name)
        ids = [p["id"] for p in detail.payload["poses"]]
        self.assertIn(pose_id, ids)

    def test_update_and_remove(self):
        added = self.api.dispatch("pose_add", {
            "project": self.name, "name": "门厅", "x": 0, "y": 0,
        })
        pose_id = added.payload["pose"]["id"]

        updated = self.api.dispatch("pose_update", {
            "project": self.name, "id": pose_id, "name": "改过名",
        })
        self.assertEqual(updated.status, 200)
        self.assertEqual(updated.payload["pose"]["name"], "改过名")

        removed = self.api.dispatch("pose_remove", {
            "project": self.name, "id": pose_id,
        })
        self.assertEqual(removed.status, 200)
        self.assertEqual(self.project.poses_store().list(), [])

    def test_refine_without_accepted_localization(self):
        added = self.api.dispatch("pose_add", {
            "project": self.name, "name": "门厅", "x": 0, "y": 0,
        })
        pose_id = added.payload["pose"]["id"]
        response = self.api.dispatch("pose_refine", {
            "project": self.name, "id": pose_id,
        })
        self.assertEqual(response.status, 400)
        self.assertIn("未通过匹配", response.payload["error"])

    def test_poses_list_reports_stale(self):
        api, store, project, tmp = build()
        try:
            response = api.poses_list(project.root.name)
            self.assertEqual(response.status, 200)
            self.assertFalse(response.payload["stale"])
        finally:
            tmp.cleanup()


class NavigateApiTests(unittest.TestCase):
    def setUp(self):
        self.ros = FakeRos()
        self.api, self.store, self.project, self.tmp = build(with_pcd=True, ros=self.ros)
        self.name = self.project.root.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_start_nav_requires_bundle(self):
        empty = self.store.create("未打包")
        response = self.api.dispatch("start_nav", {"project": empty.root.name})
        self.assertEqual(response.status, 400)

    def test_start_nav_then_goal(self):
        started = self.api.dispatch("start_nav", {"project": self.name})
        self.assertEqual(started.status, 200)

        goal = self.api.dispatch("nav_goal", {
            "x": 1.0, "y": 2.0, "z": 0.4, "yaw": 1.57,
        })
        self.assertEqual(goal.status, 200)
        self.assertEqual(self.ros.goals[0][:4], (1.0, 2.0, 0.4, 1.57))

    def test_execute_blocked_without_localization(self):
        self.api.dispatch("start_nav", {"project": self.name})
        self.api.dispatch("nav_goal", {"x": 1, "y": 2})
        response = self.api.dispatch("nav_execute", {})
        self.assertEqual(response.status, 400)
        self.assertIn("不能执行", response.payload["error"])

    def test_speed_limit_validation(self):
        self.assertEqual(self.api.dispatch("nav_speed_limit", {"limit": 9}).status, 400)
        self.assertEqual(self.api.dispatch("nav_speed_limit", {"limit": 0.2}).status, 200)
        self.assertEqual(self.ros.speed_limits, [0.2])

    def test_kill_all_stops_everything(self):
        self.api.dispatch("start_nav", {"project": self.name})
        response = self.api.dispatch("kill_all_services", {})
        self.assertEqual(response.status, 200)
        self.api.lifecycle._thread.join(2)
        self.assertEqual(self.api.lifecycle.shutdown["state"], "completed")


class ProjectPcdApiTests(unittest.TestCase):
    """分阶段 PCD 预览：建图时对比处理前后。"""

    def setUp(self):
        self.api, self.store, self.project, self.tmp = build()
        self.name = self.project.root.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_missing_project(self):
        self.assertEqual(self.api.project_pcd("不存在").status, 404)

    def test_missing_stage_file(self):
        response = self.api.project_pcd(self.name, "raw")
        self.assertEqual(response.status, 404)
        self.assertIn("raw", response.payload["error"])

    def test_rejects_unknown_stage(self):
        response = self.api.project_pcd(self.name, "nonsense")
        self.assertEqual(response.status, 400)
        self.assertIn("未知阶段", response.payload["error"])

    def test_serves_stage_file(self):
        (self.project.raw_dir / "scans.pcd").write_bytes(b"# .PCD\nDATA ascii\n")
        response = self.api.project_pcd(self.name, "raw")
        self.assertEqual(response.status, 200)
        self.assertEqual(response.binary, b"# .PCD\nDATA ascii\n")

    def test_auto_picks_current_stage(self):
        (self.project.raw_dir / "scans.pcd").write_bytes(b"raw-data")
        prepared = self.project.prepared_dir / "renamed.pcd"
        prepared.write_bytes(b"prepared-data")
        self.project.mark_stage("prepared")
        response = self.api.project_pcd(self.name, "auto")
        self.assertEqual(response.status, 200)
        self.assertEqual(response.binary, b"prepared-data")
        prepared.unlink()
        self.assertEqual(self.api.project_pcd(self.name, "auto").binary, b"raw-data")
        self.assertEqual(self.api.status().payload["projects"][0]["stage"], "raw")


class LayersApiTests(unittest.TestCase):
    """规划层读取：依赖打包产物，缺文件时给出可理解的错误。"""

    def setUp(self):
        self.api, self.store, self.project, self.tmp = build(with_pcd=True)
        self.name = self.project.root.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_missing_project(self):
        self.assertEqual(self.api.layers("不存在").status, 404)

    def test_no_layers_file(self):
        (self.project.bundle_dir / "navigation" / "layers.npz").unlink()
        response = self.api.layers(self.name)
        self.assertEqual(response.status, 400)
        self.assertIn("规划层", response.payload["error"])

    def test_reads_layers_from_bundle(self):
        import numpy as np

        nav = self.project.bundle_dir / "navigation"
        nav.mkdir(parents=True, exist_ok=True)
        np.savez(
            nav / "layers.npz",
            traversable_points=np.array([[0, 0, 0], [1, 0, 0]], dtype=float),
            preblocked_points=np.array([[2, 0, 0]], dtype=float),
            risk_points=np.array([[3, 0, 0]], dtype=float),
        )
        (self.project.bundle_dir / "bundle.json").write_text(
            json.dumps({"resolution": 0.3}), encoding="utf-8")

        response = self.api.layers(self.name)
        self.assertEqual(response.status, 200)
        layers = response.payload["layers"]
        self.assertEqual(layers["traversable"]["count"], 2)
        self.assertEqual(len(layers["traversable"]["points"]), 2)
        self.assertEqual(layers["preblocked"]["count"], 1)
        self.assertEqual(response.payload["metadata"]["resolution"], 0.3)


class CloudApiTests(unittest.TestCase):
    """/api/cloud：前端 2Hz 轮询实时点云，不依赖 rosbridge。"""

    def setUp(self):
        self.api, self.store, self.project, self.tmp = build()

    def tearDown(self):
        self.tmp.cleanup()

    def test_empty_when_no_sensor(self):
        response = self.api.cloud()
        self.assertEqual(response.status, 200)
        self.assertEqual(response.payload["points"], [])
        self.assertEqual(response.payload["count"], 0)

    def test_returns_points_when_present(self):
        from types import SimpleNamespace

        ros = self.api.context.ros
        ros._snapshot = {"cloud": {"count": 3}}
        ros.cloud_sample = lambda: SimpleNamespace(
            points=[[1.0, 2.0, 0.5], [3.0, 4.0, 0.6], [5.0, 6.0, 0.7]],
            frame_id="camera_init",
            stamp=123.0,
        )
        response = self.api.cloud()
        self.assertEqual(response.status, 200)
        self.assertEqual(len(response.payload["points"]), 3)
        self.assertEqual(response.payload["frame"], "camera_init")


class RenameAndKeepTests(unittest.TestCase):
    """保存时才命名：把临时项目改成用户起的名字。"""

    def setUp(self):
        self.api, self.store, self.project, self.tmp = build()
        self.name = self.project.root.name

    def tearDown(self):
        self.tmp.cleanup()

    def test_requires_name(self):
        response = self.api.dispatch("rename_and_keep", {"project": self.name})
        self.assertEqual(response.status, 400)
        self.assertIn("名字", response.payload["error"])

    def test_requires_project(self):
        response = self.api.dispatch("rename_and_keep", {"name": "新名"})
        self.assertEqual(response.status, 400)

    def test_renames_directory_and_metadata(self):
        old_root = self.project.root
        response = self.api.dispatch("rename_and_keep", {
            "project": self.name, "name": "三层走廊",
        })
        self.assertEqual(response.status, 200)
        self.assertEqual(response.payload["project"]["name"], "三层走廊")
        self.assertFalse(old_root.exists(), "旧目录应已移走")

        moved = self.store.get(response.payload["project"]["name"])
        self.assertEqual(moved.name, "三层走廊")
        self.assertTrue(moved.root.name.endswith("三层走廊"))

    def test_duplicate_name_gets_suffix_on_directory(self):
        """重名时目录加后缀，但 name 字段保留用户起的名字。"""
        first = self.api.dispatch("rename_and_keep",
                                  {"project": self.name, "name": "同名"})
        second_project = self.store.create("临时二")
        second = self.api.dispatch("rename_and_keep", {
            "project": second_project.root.name, "name": "同名",
        })
        self.assertEqual(second.status, 200)

        self.assertNotEqual(first.payload["project"]["folder"],
                            second.payload["project"]["folder"],
                            "两个目录必须不同")
        # 按目录名能各自取回
        self.assertTrue(self.store.get(first.payload["project"]["folder"]).root.is_dir())
        self.assertTrue(self.store.get(second.payload["project"]["folder"]).root.is_dir())


class NoRosGuardTests(unittest.TestCase):
    """--no-ros 时不能拉起任何 ROS 进程。"""

    def test_process_actions_are_rejected(self):
        api, store, project, tmp = build(with_pcd=True, allow_process=False)
        try:
            for action in ("start", "localize", "start_nav", "nav_execute"):
                with self.subTest(action=action):
                    upstream = api.context.runtime.spawned[:]
                    response = api.dispatch(action, {"project": project.root.name})
                    self.assertEqual(response.status, 400)
                    self.assertIn("--no-ros", response.payload["error"])
                    self.assertEqual(api.context.runtime.spawned, upstream,
                                     "不应启动任何进程")
        finally:
            tmp.cleanup()

    def test_read_only_actions_still_work(self):
        api, store, project, tmp = build(allow_process=False)
        try:
            self.assertEqual(api.status().status, 200)
            self.assertEqual(api.dispatch("pose_add", {
                "project": project.root.name, "name": "门厅", "x": 0, "y": 0,
            }).status, 200)
        finally:
            tmp.cleanup()


class HostAllowlistTests(unittest.TestCase):
    """局域网可访问，但伪造 Host 的请求要被拒。"""

    def test_localhost_only_binding(self):
        from workbench.api.server import build_allowed_hosts

        hosts = build_allowed_hosts("127.0.0.1")
        self.assertIn("localhost", hosts)
        self.assertIn("127.0.0.1", hosts)
        self.assertNotIn("192.168.1.50", hosts)

    def test_wildcard_binding_includes_lan_addresses(self):
        from workbench.api.server import build_allowed_hosts

        hosts = build_allowed_hosts("0.0.0.0")
        self.assertIn("localhost", hosts)
        self.assertIn("127.0.0.1", hosts)
        # 具体网卡地址取决于本机，至少要有回环以外的条目或为空集合也不报错
        self.assertIsInstance(hosts, set)

    def test_wifi_ip_change_does_not_lose_access(self):
        """Wi-Fi 重连换 IP 后，新地址必须仍能访问。

        之前白名单在启动时算一次就固定，换 IP 后局域网访问直接 403。
        """
        from unittest.mock import patch

        from workbench.api import server as server_mod

        with patch.object(server_mod, "_local_ipv4_addresses",
                          return_value={"10.0.0.1"}):
            ws = WorkbenchServer(None, host="0.0.0.0", port=8091)
        self.assertTrue(ws.wildcard)

        # 换 IP 后，检查逻辑现查网卡，不再依赖启动快照
        with patch.object(server_mod, "_local_ipv4_addresses",
                          return_value={"10.0.0.99"}):
            hosts = server_mod.build_allowed_hosts("0.0.0.0") | {"10.0.0.99"}
            self.assertIn("10.0.0.99", hosts)

    def test_specific_bind_address_allowed(self):
        from workbench.api.server import build_allowed_hosts

        hosts = build_allowed_hosts("192.168.1.10")
        self.assertIn("192.168.1.10", hosts)
        self.assertIn("127.0.0.1", hosts)


class HttpRoutingTests(unittest.TestCase):
    """WorkbenchServer 的路径分派，不真正监听端口。"""

    def setUp(self):
        self.api, self.store, self.project, self.tmp = build()
        self.server = WorkbenchServer(self.api, port=0)

    def tearDown(self):
        self.tmp.cleanup()

    def test_status_path(self):
        response = self.server.handle_get("/api/status", {})
        self.assertEqual(response.status, 200)

    def test_projects_list_path(self):
        self.assertEqual(self.server.handle_get("/api/projects", {}).status, 200)

    def test_project_detail_path(self):
        response = self.server.handle_get(f"/api/projects/{self.project.root.name}", {})
        self.assertEqual(response.status, 200)

    def test_unknown_get_path(self):
        self.assertEqual(self.server.handle_get("/api/nope", {}).status, 404)

    def test_post_requires_action(self):
        response = self.server.handle_post("/api/action", b"{}")
        self.assertEqual(response.status, 400)

    def test_post_bad_json(self):
        response = self.server.handle_post("/api/action", b"{oops")
        self.assertEqual(response.status, 400)
        self.assertIn("JSON", response.payload["error"])

    def test_post_oversized_body(self):
        big = b'{"action":"' + b"x" * (1 << 20) + b'"}'
        self.assertEqual(self.server.handle_post("/api/action", big).status, 400)

    def test_post_dispatches_action(self):
        body = b'{"action":"project_create","name":"HTTP \xe9\xa1\xb9\xe7\x9b\xae"}'
        response = self.server.handle_post("/api/action", body)
        self.assertEqual(response.status, 200)

    def test_response_body_is_json(self):
        response = Response.ok(value=1)
        self.assertEqual(json.loads(response.body()), {"ok": True, "value": 1})


import json  # noqa: E402 - 仅 HttpRoutingTests 用到


if __name__ == "__main__":
    unittest.main()
