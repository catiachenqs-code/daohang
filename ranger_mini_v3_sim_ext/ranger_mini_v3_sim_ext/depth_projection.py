"""将深度图像反投影为 d435_link 前左上 (FLU: +X 前, +Y 左, +Z 上) 三维点云（纯 NumPy）。

解决上游 Gazebo Fortress 仿真中 depth_camera 的三处失配：
1. 仿真 /depth/image_raw 的 frame_id 为 "ranger_mini_v3/base_link/d435_depth"，不在 TF 树中；
2. URDF 中 d435_link 采用车体系 (+X 前, +Y 左, +Z 上) 而非 ROS 光学系 (+Z 前, +X 右, +Y 下)；
3. /depth/image_raw 与 /depth/camera_info 时间戳不同步导致 image_transport 同步器丢帧。
"""
from __future__ import annotations

from typing import Tuple

import numpy as np


def decode_depth_buffer(
    raw_bytes: bytes,
    height: int,
    width: int,
    encoding: str,
    is_bigendian: bool = False,
) -> np.ndarray:
    """把 sensor_msgs/Image 字节流解码为米制 (H, W) float32 深度矩阵。"""
    h, w = int(height), int(width)
    if h <= 0 or w <= 0 or not raw_bytes:
        return np.empty((0, 0), dtype=np.float32)

    enc = str(encoding or "").strip().upper()
    endian = ">" if bool(is_bigendian) else "<"
    if enc in ("32FC1", "TYPE_32FC1"):
        dt = np.dtype(np.float32).newbyteorder(endian)
        arr = np.frombuffer(raw_bytes, dtype=dt, count=h * w).astype(np.float32, copy=False)
        return arr.reshape((h, w))
    if enc in ("16UC1", "TYPE_16UC1", "MONO16"):
        dt = np.dtype(np.uint16).newbyteorder(endian)
        arr = np.frombuffer(raw_bytes, dtype=dt, count=h * w).astype(np.float32) * 1.0e-3
        return arr.reshape((h, w))
    raise ValueError(f"不支持的深度图像编码: {encoding}")


def depth_image_to_flu_points(
    depth_m: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    decimation: int = 3,
    min_depth: float = 0.10,
    max_depth: float = 6.0,
) -> np.ndarray:
    """将 (H, W) 米制深度图反投影为 FLU (+X 前, +Y 左, +Z 上) 下的 (N, 3) float32 点云。"""
    if depth_m.size == 0:
        return np.empty((0, 3), dtype=np.float32)
    if fx <= 0.0 or fy <= 0.0:
        raise ValueError(f"相机焦距非法: fx={fx}, fy={fy}")

    step = max(1, int(decimation))
    sub = depth_m[::step, ::step]
    mask = np.isfinite(sub) & (sub >= float(min_depth)) & (sub <= float(max_depth))
    if not np.any(mask):
        return np.empty((0, 3), dtype=np.float32)

    h, w = depth_m.shape
    vs = np.arange(0, h, step, dtype=np.float32)
    us = np.arange(0, w, step, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)

    d = sub[mask].astype(np.float32, copy=False)
    u = uu[mask]
    v = vv[mask]

    x = d
    y = -(u - np.float32(cx)) * d / np.float32(fx)
    z = -(v - np.float32(cy)) * d / np.float32(fy)
    return np.column_stack((x, y, z)).astype(np.float32, copy=False)


def pack_flu_points_xyz(pts_xyz: np.ndarray) -> Tuple[bytes, int, int]:
    """打包 (N, 3) float32 点云为 PointCloud2 紧凑字节流 (blob, count, point_step=12)。"""
    arr = np.asarray(pts_xyz, dtype=np.float32).reshape((-1, 3))
    return arr.tobytes(), int(arr.shape[0]), 12
