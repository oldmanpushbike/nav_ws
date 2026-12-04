import json
import math
import unittest
import tempfile
from pathlib import Path
from workbench.maps.project import ProjectStore
from workbench.tasks.mapping import LocalizeTask
from tests.workbench.test_tasks import FakeRuntime, make_context

from workbench.runtime.transforms import body_pose_in_map
from workbench.runtime.ros import RosBridge
from tests.workbench.test_ros import make_odometry_msg, make_string_msg


class LocalizationFrameTests(unittest.TestCase):
    def test_localizer_loads_configuration_and_keeps_radians(self):
        with tempfile.TemporaryDirectory() as directory:
            project = ProjectStore(Path(directory)).create('test')
            (project.bundle_dir / 'localization.pcd').write_text('test')
            project.mark_stage('bundle')
            runtime = FakeRuntime()
            task = LocalizeTask(make_context(runtime=runtime))
            result = task.start(project=project, initial_pose={
                'x': 1, 'y': 2, 'z': .4, 'yaw': math.pi/2, 'source': 'manual',
            })
            self.assertTrue(result.ok, result.message)
            args = next(args for name, args, _ in runtime.spawned if name == 'localization')
            self.assertIn('--params-file', args)
            self.assertIn('init_yaw:=' + str(math.pi/2), args)
            self.assertFalse(any(arg.startswith('init_source:=') for arg in args))

    def test_frame_transform_is_not_body_pose(self):
        matrix = [[0, -1, 0, 3], [1, 0, 0, -2], [0, 0, 1, .4], [0, 0, 0, 1]]
        pose = body_pose_in_map(matrix, dict(x=1, y=2, z=.1, yaw=.2, fresh=True))
        self.assertAlmostEqual(pose['x'], 1)
        self.assertAlmostEqual(pose['y'], -1)
        self.assertAlmostEqual(pose['z'], .5)
        self.assertAlmostEqual(pose['yaw'], math.pi/2 + .2)

    def test_stale_odometry_cannot_refine_a_pose(self):
        with self.assertRaisesRegex(ValueError, '不新鲜'):
            body_pose_in_map([[1, 0, 0, 0]]*4, dict(fresh=False))

    def test_snapshot_produces_map_pose_and_trajectory(self):
        bridge = RosBridge(autostart=False)
        bridge._on_odometry(make_odometry_msg(x=1, y=2, z=.1, yaw=.2))
        bridge._on_localization(make_string_msg(json.dumps({
            'accepted': True,
            'transform': [[0, -1, 0, 3], [1, 0, 0, -2], [0, 0, 1, .4], [0, 0, 0, 1]],
        })))
        snapshot = bridge.snapshot()
        self.assertAlmostEqual(snapshot['map_pose']['x'], 1)
        self.assertAlmostEqual(snapshot['map_pose']['y'], -1)
        self.assertAlmostEqual(snapshot['map_pose']['yaw'], math.pi/2+.2)
        self.assertTrue(snapshot['map_pose']['fresh'])
        self.assertEqual(snapshot['odometry']['frame_id'], 'camera_init')
        self.assertEqual(snapshot['map_pose']['frame_id'], 'map')
        self.assertAlmostEqual(snapshot['map_trajectory'][0][0], 1)
        bridge.localization_status.received_at -= 10
        stale = bridge.snapshot()
        self.assertFalse(stale['localization']['accepted'])
        self.assertIsNone(stale['map_pose'])

    def test_new_session_clears_previous_localization(self):
        bridge = RosBridge(autostart=False)
        bridge._on_localization(make_string_msg('{"accepted":true}'))
        self.assertTrue(bridge.localization()['accepted'])
        bridge.clear_localization()
        self.assertEqual(bridge.localization(), {})
