"""点云解包、高度带/ROI 裁剪与二维去噪（纯 NumPy，不依赖 rclpy）。"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

# sensor_msgs/msg/PointField datatype -> numpy dtype
_FIELD_DTYPES = {
    1: np.int8,
    2: np.uint8,
    3: np.int16,
    4: np.uint16,
    5: np.int32,
    6: np.uint32,
    7: np.float32,
    8: np.float64,
}


def unpack_pointcloud2_xyz(msg, stride_step: int = 1) -> np.ndarray:
    """从 ``sensor_msgs/PointCloud2`` 兼容对象解包有限 xyz 点 (N, 3)。

    直接按 ``fields`` 偏移与 ``point_step`` 用 NumPy 结构化视图解包，
    不强依赖 ``sensor_msgs_py``，同时兼容任意点字段顺序与大小端。
    """
    n_pts = int(msg.width) * int(msg.height)
    if n_pts <= 0 or not msg.data:
        return np.empty((0, 3), dtype=float)

    point_step = int(msg.point_step)
    if point_step < 12:
        raise ValueError(f"PointCloud2 point_step 过小: {point_step}")

    offsets = {}
    dtypes = {}
    endian = ">" if bool(getattr(msg, "is_bigendian", False)) else "<"
    for f in msg.fields:
        name = str(f.name)
        if name in ("x", "y", "z"):
            base_dt = _FIELD_DTYPES.get(int(f.datatype))
            if base_dt is None:
                raise ValueError(f"不支持的 PointField datatype: {f.datatype}")
            offsets[name] = int(f.offset)
            dtypes[name] = np.dtype(base_dt).newbyteorder(endian)

    if len(offsets) < 3:
        raise ValueError("PointCloud2 缺少 x/y/z 字段")

    raw = np.frombuffer(msg.data, dtype=np.uint8)
    usable = min(n_pts, raw.size // point_step)
    if usable <= 0:
        return np.empty((0, 3), dtype=float)

    step = max(1, int(stride_step))
    raw = raw[:usable * point_step].reshape(usable, point_step)
    if step > 1:
        raw = raw[::step]

    cols = []
    for axis in ("x", "y", "z"):
        off = offsets[axis]
        dt = dtypes[axis]
        arr = np.frombuffer(
            np.ascontiguousarray(raw[:, off:off + dt.itemsize]).tobytes(),
            dtype=dt,
        ).astype(float)
        cols.append(arr)
    pts = np.column_stack(cols)
    finite = np.all(np.isfinite(pts), axis=1)
    return pts[finite]


def pack_xyz_to_pointcloud2_fields(pts_xyz: np.ndarray) -> Tuple[bytes, int, int]:
    """把 (N, 3) 点打包为标准紧凑 float32 XYZ 字节流，返回 (bytes, n_pts, point_step=12)。"""
    pts = np.asarray(pts_xyz, dtype=np.float32).reshape(-1, 3)
    return pts.tobytes(), int(pts.shape[0]), 12


def crop_height_and_roi(
    pts_xyz: np.ndarray,
    z_min: float,
    z_max: float,
    center_xy: Tuple[float, float],
    roi_radius: float,
) -> np.ndarray:
    """按高度带 ``[z_min, z_max]`` 和先验水平半径裁剪点云，返回 (M, 3)。"""
    pts = np.asarray(pts_xyz, dtype=float)
    if pts.size == 0:
        return np.empty((0, 3), dtype=float)
    pts = pts.reshape(-1, 3)
    finite = np.all(np.isfinite(pts), axis=1)
    pts = pts[finite]
    if pts.shape[0] == 0:
        return pts

    z_mask = (pts[:, 2] >= float(z_min)) & (pts[:, 2] <= float(z_max))
    dx = pts[:, 0] - float(center_xy[0])
    dy = pts[:, 1] - float(center_xy[1])
    r2 = dx * dx + dy * dy
    r_max2 = float(roi_radius) * float(roi_radius)
    return pts[z_mask & (r2 <= r_max2)]


def denoise_xy(
    pts_xy: np.ndarray,
    cell_size: float = 0.02,
    min_neighbors: int = 3,
) -> np.ndarray:
    """基于 3x3 邻域二维栅格计数的离群噪点滤除。

    保留局部 3x3 邻域内点数 >= min_neighbors 的点，滤除孤立随机杂点；
    当点数太少或过滤后为空时按原样/非空规则保护返回。
    """
    pts = np.asarray(pts_xy, dtype=float)
    if pts.size == 0:
        return np.empty((0, 2), dtype=float)
    pts = pts.reshape(-1, 2)
    if pts.shape[0] < max(1, int(min_neighbors)):
        return pts
    cs = max(1e-4, float(cell_size))
    cells = np.floor(pts / cs).astype(np.int64)

    # 用字典统计每个格子的点数，再查询 3x3 邻域总数（O(N)，无平方开销）
    unique_cells, counts = np.unique(cells, axis=0, return_counts=True)
    grid_counts = {
        (int(c[0]), int(c[1])): int(cnt)
        for c, cnt in zip(unique_cells, counts)
    }

    keep = np.zeros(pts.shape[0], dtype=bool)
    thresh = int(min_neighbors)
    for idx, (gx, gy) in enumerate(cells):
        total = 0
        gx_i, gy_i = int(gx), int(gy)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                total += grid_counts.get((gx_i + dx, gy_i + dy), 0)
        if total >= thresh:
            keep[idx] = True

    filtered = pts[keep]
    return filtered if filtered.shape[0] > 0 else pts
