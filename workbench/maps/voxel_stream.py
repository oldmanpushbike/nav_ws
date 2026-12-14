"""Memory-bounded voxel centroids for large uncompressed PCD recordings."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from .preview import binary_pcd_layout

_BITS = 21
_BIAS = 1 << (_BITS - 1)
DEFAULT_MAX_VOXELS = 8_000_000


def _reduce(keys, values, max_voxels):
    keys, group = np.unique(keys, return_inverse=True)
    if len(keys) > max_voxels:
        raise ValueError(f"下采样后占用体素超过 {max_voxels:,} 个（内存保护上限），请分区域处理，或确认可降低精度后再调大体素")
    sums = np.column_stack([np.bincount(group, weights=column) for column in values])
    return keys, sums


def voxel_binary_pcd(path: Path, voxel: float, *, chunk_points=1_000_000,
                     max_voxels=DEFAULT_MAX_VOXELS):
    """Read every input point in bounded batches; merge sums/counts across batches."""
    if not np.isfinite(voxel) or voxel <= 0 or chunk_points <= 0 or max_voxels <= 0:
        raise ValueError("无效的体素或分块参数")
    tiers = []
    finite_count = 0

    def merge(a, b):
        keys = np.concatenate((a[0], b[0]))
        values = (np.concatenate((a[1][:, i], b[1][:, i])) for i in range(4))
        return _reduce(keys, values, max_voxels)

    with path.open("rb") as stream:
        layout = binary_pcd_layout(stream)
        if layout is None:
            raise ValueError("大型地图处理需要未压缩 binary PCD")
        _, n, dtype = layout
        # Bound the input buffer even when a PCD has many extra per-point fields.
        chunk_points = min(chunk_points, max(1, (32 << 20) // dtype.itemsize))
        for offset in range(0, n, chunk_points):
            count = min(chunk_points, n - offset)
            records = np.fromfile(stream, dtype=dtype, count=count)
            if len(records) != count:
                raise ValueError("点云还未完整保存，请稍后再试")
            xyz = np.column_stack([records[axis] for axis in "xyz"]).astype(np.float64, copy=False)
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            if not len(xyz):
                continue
            finite_count += len(xyz)
            index = np.floor(xyz / voxel)
            if index.min() < -_BIAS or index.max() >= _BIAS:
                raise ValueError("点云坐标超出体素处理范围，请检查异常坐标或增大体素尺寸")
            index = index.astype(np.int64) + _BIAS
            keys = (index[:, 0] << (2 * _BITS)) | (index[:, 1] << _BITS) | index[:, 2]
            batch = _reduce(keys, (xyz[:, 0], xyz[:, 1], xyz[:, 2], np.ones(len(xyz))), max_voxels)
            # Binary merges avoid repeatedly scanning the entire accumulated map.
            for tier in range(len(tiers)):
                if tiers[tier] is None:
                    tiers[tier] = batch
                    break
                batch = merge(tiers[tier], batch)
                tiers[tier] = None
            else:
                tiers.append(batch)

    combined = None
    for batch in tiers:
        if batch is not None:
            combined = batch if combined is None else merge(combined, batch)
    if combined is None:
        raise ValueError("没有有效点")
    sums = combined[1]
    return finite_count, sums[:, :3] / sums[:, 3:]
