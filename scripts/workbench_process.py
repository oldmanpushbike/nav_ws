#!/usr/bin/env python3
"""Non-destructive PCD preparation; output is NOT a navigation map package."""
import json
from pathlib import Path
import sys
from datetime import datetime

import numpy as np
import open3d as o3d


def main():
    source = Path(sys.argv[1]).resolve()
    voxel = float(sys.argv[2])
    print(f'读取 {source}', flush=True)
    cloud = o3d.io.read_point_cloud(str(source))
    points = np.asarray(cloud.points)
    points = points[np.isfinite(points).all(axis=1)]
    if len(points) < 30:
        raise ValueError('有效点数不足 30，无法处理')
    cloud.points = o3d.utility.Vector3dVector(points)
    original_count = len(points)
    print(f'有效点数 {original_count}；统计降噪', flush=True)
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/jie_3d_nav/jie_octomap'))
    from jie_octomap.pcd_processing import statistical_filter
    cloud, _ = statistical_filter(cloud)
    cloud = cloud.voxel_down_sample(voxel)
    if len(cloud.points) < 30:
        raise ValueError('处理后点数不足，请检查输入和参数')
    # Preserve coordinates by default: automatic lowest-percentile shifts can
    # mistake stairs/low obstacles for ground and invalidate localization origins.
    out = Path(__file__).resolve().parents[1] / 'maps' / datetime.now().strftime('prepared_%Y%m%d_%H%M%S_%f')
    out.mkdir(parents=True)
    target = out / 'localization.pcd'
    if not o3d.io.write_point_cloud(str(target), cloud):
        raise RuntimeError('写入 PCD 失败')
    manifest = dict(source=str(source), points_before=original_count, points_after=len(cloud.points),
                    voxel_m=voxel, transform=np.eye(4).tolist(),
                    filter_implementation='jie_octomap.pcd_processing.statistical_filter',
                    status='pcd_prepared_not_navigation_ready',
                    note='坐标系未改变；尚未确认地面、生成 OctoMap 和规划层')
    (out / 'processing.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2))
    print(f'完成：{target}\n注意：仅为预处理 PCD，不是可导航地图包。', flush=True)


if __name__ == '__main__':
    main()
