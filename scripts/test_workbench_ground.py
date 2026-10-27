#!/usr/bin/env python3
import tempfile
import unittest
from pathlib import Path
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation
from workbench_ground import level


class GroundTests(unittest.TestCase):
    def test_rigid_level_preserves_distances(self):
        with tempfile.TemporaryDirectory() as root:
            root = Path(root)
            x,y = np.meshgrid(np.linspace(-2,2,20),np.linspace(-2,2,20))
            points = np.column_stack([x.ravel(),y.ravel(),np.zeros(x.size)])
            points = points @ Rotation.from_euler('x',10,degrees=True).as_matrix().T
            points[:,2] += .7
            normal = Rotation.from_euler('x',10,degrees=True).apply([0,0,1])
            plane = [*normal, -normal[2]*.7]
            cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
            source = root/'source.pcd'
            o3d.io.write_point_cloud(str(source),cloud)
            target = level(source,dict(plane=plane),root)
            result = np.asarray(o3d.io.read_point_cloud(str(root/target)).points)
            self.assertLess(np.max(np.abs(result[:,2])),1e-6)
            self.assertAlmostEqual(np.linalg.norm(result[0]-result[-1]),
                                   np.linalg.norm(points[0]-points[-1]),places=5)
            self.assertTrue(source.exists())
            self.assertTrue((root/target).with_name('processing.json').exists())


if __name__ == '__main__':
    unittest.main()
