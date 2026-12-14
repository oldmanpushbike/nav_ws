import struct
import tempfile
import unittest
from pathlib import Path

from workbench.maps.preview import sample_binary_pcd
from workbench.maps.voxel_stream import voxel_binary_pcd


class PcdPreviewTests(unittest.TestCase):
    @staticmethod
    def binary_pcd(path, points, count=None):
        n = len(points) if count is None else count
        header = (
            f'FIELDS intensity z x y normal\nSIZE 2 4 4 4 4\nTYPE U F F F F\n'
            f'COUNT 1 1 1 1 3\nWIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA binary\n'
        ).encode()
        with path.open('wb') as stream:
            stream.write(header)
            for point in points:
                x, y, z = point
                stream.write(struct.pack('<H6f', 3, z, x, y, 0, 0, 0))

    def test_binary_fields_and_bounded_sampling(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'full.pcd'
            self.binary_pcd(path, [(i, i + 1, i + 2) for i in range(1000)])
            n, points = sample_binary_pcd(path, 64)
            self.assertEqual(n, 1000)
            self.assertEqual(len(points), 64)
            self.assertEqual(points[0].tolist(), [0, 1, 2])
            self.assertEqual(points[-1].tolist(), [999, 1000, 1001])

    def test_voxel_centroids_use_points_across_chunk_boundaries(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'map.pcd'
            self.binary_pcd(path, [(1.1, 0, 0), (-0.1, 0, 0), (1.4, 0, 0),
                                   (float('nan'), 0, 0), (1.7, 0, 0)])
            n, points = voxel_binary_pcd(path, 1.0, chunk_points=2)
            self.assertEqual(n, 4)
            self.assertEqual(len(points), 2)
            self.assertAlmostEqual(points[0][0], -0.1)
            self.assertAlmostEqual(points[1][0], 1.4)
            with self.assertRaisesRegex(ValueError, '超过 1 个'):
                voxel_binary_pcd(path, 1.0, chunk_points=1, max_voxels=1)

    def test_truncated_binary_detected_before_mapping(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'truncated.pcd'
            self.binary_pcd(path, [(0, 0, 0)], count=10)
            with self.assertRaisesRegex(ValueError, '文件不完整'):
                sample_binary_pcd(path, 32)

    def test_other_format_falls_back(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'ascii.pcd'
            path.write_text('DATA ascii\n')
            self.assertIsNone(sample_binary_pcd(path, 32))
