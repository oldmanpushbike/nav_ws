"""Ground candidate proposal and rigid leveling, with explicit human confirmation."""
import json
from pathlib import Path
from datetime import datetime
import numpy as np
import open3d as o3d
from scipy.spatial.transform import Rotation


def load(path):
    cloud = o3d.io.read_point_cloud(str(path))
    cloud.remove_non_finite_points()
    if len(cloud.points) < 100:
        raise ValueError('有效点数不足 100')
    return cloud


def propose(path):
    cloud = load(path).voxel_down_sample(0.12)
    # Bound proposal cost; full-resolution source is never modified here.
    if len(cloud.points) > 150000:
        cloud = cloud.uniform_down_sample(int(np.ceil(len(cloud.points)/150000)))
    candidates = []
    working = cloud
    for _ in range(6):
        if len(working.points) < 100:
            break
        plane, indices = working.segment_plane(distance_threshold=0.06, ransac_n=3, num_iterations=600)
        plane = np.asarray(plane, dtype=float)
        plane /= np.linalg.norm(plane[:3])
        if plane[2] < 0:
            plane = -plane
        points = np.asarray(working.points)[indices]
        tilt = np.degrees(np.arccos(np.clip(plane[2], -1, 1)))
        if tilt < 25 and len(points) >= 100:
            candidates.append(dict(plane=plane.tolist(), tilt=float(tilt), count=len(points),
                                   height=float(np.median(points[:, 2])),
                                   rmse=float(np.sqrt(np.mean((points @ plane[:3]+plane[3])**2))),
                                   points=points[::max(1, int(np.ceil(len(points)/15000)))].tolist()))
        working = working.select_by_index(indices, invert=True)
    if not candidates:
        raise ValueError('未找到倾角小于 25° 的稳定平面；请检查地图，暂不支持手动框选地面')
    # Offer alternatives: the lowest detected plane may still be a table/platform.
    return sorted(candidates, key=lambda c: c['height'])


def level(source, candidate, maps, *, output_dir=None):
    plane = np.asarray(candidate['plane'])
    rotation, _ = Rotation.align_vectors([[0, 0, 1]], [plane[:3]])
    transform = np.eye(4)
    transform[:3, :3] = rotation.as_matrix()
    transform[2, 3] = plane[3]
    cloud = load(source)
    cloud.transform(transform)
    out = Path(output_dir) if output_dir is not None else maps / datetime.now().strftime('leveled_%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True, exist_ok=output_dir is not None)
    if not o3d.io.write_point_cloud(str(out/'localization.pcd'), cloud):
        raise RuntimeError('找平 PCD 写入失败')
    (out/'processing.json').write_text(json.dumps(dict(source=str(source),
        operation='confirmed_ground_rigid_leveling', transform=transform.tolist(),
        ground={k:v for k,v in candidate.items() if k!='points'},
        status='pcd_leveled_not_navigation_ready',
        note='整个点云刚体变换，参考地面设为 z=0；定位初始高度必须使用新坐标'),
        ensure_ascii=False, indent=2))
    return str((out/'localization.pcd').relative_to(maps))
