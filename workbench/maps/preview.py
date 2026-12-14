"""Bounded reading of uncompressed PCD, without loading the full cloud."""
from __future__ import annotations

import mmap
import os
from pathlib import Path


def binary_pcd_layout(stream):
    """Read a bounded PCD header, returning (record offset, count, XYZ dtype)."""
    import numpy as np

    header: dict[str, list[str]] = {}
    while stream.tell() < 65536:
        line = stream.readline(8192)
        if not line:
            raise ValueError("PCD 缺少 DATA 文件头")
        words = line.decode("ascii").split()
        if not words or words[0].startswith("#"):
            continue
        key = words[0].upper()
        header[key] = words[1:]
        if key == "DATA":
            break
    if header.get("DATA") is None:
        raise ValueError("PCD 文件头过长或缺少 DATA")
    if header["DATA"] != ["binary"]:
        return None

    offset = stream.tell()
    fields = header["FIELDS"]
    sizes = [int(value) for value in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(value) for value in header.get("COUNT", ["1"] * len(fields))]
    if not (len(fields) == len(sizes) == len(types) == len(counts)) or any(
        size <= 0 or count <= 0 for size, count in zip(sizes, counts)
    ):
        raise ValueError("PCD 字段定义无效")
    stride = sum(size * count for size, count in zip(sizes, counts))
    n = int(header["POINTS"][0]) if "POINTS" in header else (
        int(header["WIDTH"][0]) * int(header["HEIGHT"][0])
    )
    if n <= 0:
        raise ValueError("点云为空")
    if offset + n * stride > os.fstat(stream.fileno()).st_size:
        raise ValueError("点云文件不完整，等录制保存完成后再试")
    dtype = {"names": [], "formats": [], "offsets": [], "itemsize": stride}
    kind = {"F": "f", "I": "i", "U": "u"}
    offsets = np.cumsum([0, *(size * count for size, count in zip(sizes, counts))])
    for axis in "xyz":
        idx = fields.index(axis)
        dtype["names"].append(axis)
        dtype["formats"].append(np.dtype(f"<{kind[types[idx]]}{sizes[idx]}"))
        dtype["offsets"].append(int(offsets[idx]))
    return offset, n, np.dtype(dtype)


def sample_binary_pcd(path: Path, limit: int):
    """Return (declared count, sampled XYZ), or None for non-binary PCD."""
    import numpy as np

    if limit <= 0:
        raise ValueError("预览点数必须大于零")
    with path.open("rb") as stream:
        layout = binary_pcd_layout(stream)
        if layout is None:
            return None
        offset, n, dtype = layout
        budget = min(n, limit)
        if n == budget:
            indices = slice(0, budget)
        else:
            block = min(16, budget)
            blocks = (budget + block - 1) // block
            starts = np.linspace(0, n - block, blocks, dtype=np.int64)
            indices = (starts[:, None] + np.arange(block)).ravel()[:budget]

        with mmap.mmap(stream.fileno(), offset=0, length=0, access=mmap.ACCESS_READ) as mapped:
            if hasattr(mapped, "madvise") and hasattr(mmap, "MADV_RANDOM"):
                mapped.madvise(mmap.MADV_RANDOM)
            records = np.ndarray((n,), dtype=dtype, buffer=mapped, offset=offset)
            try:
                sample = records[indices]
                try:
                    xyz = np.column_stack([sample[axis] for axis in "xyz"])
                finally:
                    del sample
            finally:
                del records
        return n, xyz[np.isfinite(xyz).all(axis=1)]
