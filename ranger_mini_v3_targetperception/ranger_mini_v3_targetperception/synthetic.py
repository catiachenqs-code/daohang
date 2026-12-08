"""合成 3D 钢筋网片点云生成器（单测与离线/无 Gazebo 冒烟共用）。

参照 ``laboratory.sdf`` 实测尺寸：
- ``rebar_vertical``：约 0.58 m 宽 × 0.04 m 厚 × 0.58 m 高（z ≈ 0.03..0.60 m）；
- ``rebar_flat``：约 0.58 m × 0.58 m 网格，平放在 z ≈ 0.52 m（四角墩高 0.50 m）。
"""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np


def _rotate_translate_xy(pts_xyz: np.ndarray,
                         pose_xy_yaw: Tuple[float, float, float]) -> np.ndarray:
    tx, ty, yaw = float(pose_xy_yaw[0]), float(pose_xy_yaw[1]), float(pose_xy_yaw[2])
    c, s = math.cos(yaw), math.sin(yaw)
    out = np.array(pts_xyz, dtype=float, copy=True)
    x = out[:, 0].copy()
    y = out[:, 1].copy()
    out[:, 0] = tx + c * x - s * y
    out[:, 1] = ty + s * x + c * y
    return out


def make_vertical_mesh_points(
    pose_xy_yaw: Tuple[float, float, float],
    length: float = 0.58,
    height_range: Tuple[float, float] = (0.03, 0.60),
    n_bars: int = 5,
    pts_per_bar: int = 25,
    noise_sigma: float = 0.0,
    occlusion_ratio: float = 0.0,
    occlusion_side: str = "center",
    visible_half: Optional[str] = None,
    n_outliers: int = 0,
    seed: int = 0,
) -> np.ndarray:
    """生成竖放 5x5 网片（外框+十字筋）三维点云。"""
    rng = np.random.default_rng(seed)
    xs = np.linspace(-0.5 * length, 0.5 * length, n_bars)
    zs = np.linspace(height_range[0], height_range[1], n_bars)
    pts = []
    # 竖杆
    z_samples = np.linspace(height_range[0], height_range[1], pts_per_bar)
    for xv in xs:
        for zv in z_samples:
            pts.append((xv, 0.0, zv))
    # 横杆
    x_samples = np.linspace(-0.5 * length, 0.5 * length, pts_per_bar)
    for zv in zs:
        for xv in x_samples:
            pts.append((xv, 0.0, zv))
    arr = np.asarray(pts, dtype=float)

    if visible_half == "left":
        arr = arr[arr[:, 0] <= 0.02]
    elif visible_half == "right":
        arr = arr[arr[:, 0] >= -0.02]

    if occlusion_ratio > 0.0:
        if occlusion_side == "center":
            half_gap = 0.5 * length * float(occlusion_ratio)
            arr = arr[np.abs(arr[:, 0]) >= half_gap]
        else:
            keep = rng.random(arr.shape[0]) >= float(occlusion_ratio)
            arr = arr[keep]

    if noise_sigma > 0.0 and arr.shape[0] > 0:
        arr += rng.normal(0.0, noise_sigma, size=arr.shape)

    world = _rotate_translate_xy(arr, pose_xy_yaw)
    if n_outliers > 0:
        cx, cy = float(pose_xy_yaw[0]), float(pose_xy_yaw[1])
        out_pts = np.column_stack([
            cx + rng.uniform(-0.85, 0.85, size=n_outliers),
            cy + rng.uniform(-0.85, 0.85, size=n_outliers),
            rng.uniform(height_range[0], height_range[1], size=n_outliers),
        ])
        world = np.vstack([world, out_pts])
    return world


def make_flat_support_points(
    pose_xy_yaw: Tuple[float, float, float],
    outer_half: Tuple[float, float] = (0.36, 0.36),
    inner_half: Tuple[float, float] = (0.16, 0.16),
    sensor_xy: Tuple[float, float] = (-1.25, 0.25),
    z_band: Tuple[float, float] = (0.45, 0.51),
    n_along: int = 20,
    n_z: int = 10,
    include_surface: bool = True,
    surface_z: float = 0.52,
    size_xy: Tuple[float, float] = (0.58, 0.58),
    noise_sigma: float = 0.0,
    seed: int = 0,
) -> np.ndarray:
    """生成"平放网片 + 4 角墩"合成点云（目标系下建模，再变换到世界系）。

    只保留**从 ``sensor_xy`` 几何可见**的角墩竖直面（面外法向朝向传感器一侧），
    与真实深度相机的可见性一致；角墩顶面（水平面）不生成。
    ``sensor_xy`` 为目标系下的传感器位置。
    """
    rng = np.random.default_rng(seed)
    cx = 0.5 * (float(outer_half[0]) + float(inner_half[0]))
    cy = 0.5 * (float(outer_half[1]) + float(inner_half[1]))
    hx = 0.5 * (float(outer_half[0]) - float(inner_half[0]))
    hy = 0.5 * (float(outer_half[1]) - float(inner_half[1]))
    zs = np.linspace(float(z_band[0]), float(z_band[1]), n_z)
    pts = []
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            bx, by = sx * cx, sy * cy
            ys = np.linspace(by - hy, by + hy, n_along)
            xs = np.linspace(bx - hx, bx + hx, n_along)
            if float(sensor_xy[0]) < bx - hx:      # -x 面（外法向 -x）
                for yv in ys:
                    for zv in zs:
                        pts.append((bx - hx, yv, zv))
            if float(sensor_xy[0]) > bx + hx:      # +x 面（外法向 +x）
                for yv in ys:
                    for zv in zs:
                        pts.append((bx + hx, yv, zv))
            if float(sensor_xy[1]) < by - hy:      # -y 面（外法向 -y）
                for xv in xs:
                    for zv in zs:
                        pts.append((xv, by - hy, zv))
            if float(sensor_xy[1]) > by + hy:      # +y 面（外法向 +y）
                for xv in xs:
                    for zv in zs:
                        pts.append((xv, by + hy, zv))
    arr = np.asarray(pts, dtype=float).reshape(-1, 3)

    if include_surface:
        lx, ly = float(size_xy[0]), float(size_xy[1])
        grid = np.linspace(-0.5, 0.5, 9)
        surf = [(gx * lx, gy * ly, float(surface_z)) for gx in grid for gy in grid]
        arr = np.vstack([arr, np.asarray(surf, dtype=float)])

    if noise_sigma > 0.0 and arr.shape[0] > 0:
        arr = arr + rng.normal(0.0, noise_sigma, size=arr.shape)

    return _rotate_translate_xy(arr, pose_xy_yaw)


def make_flat_mesh_points(
    pose_xy_yaw: Tuple[float, float, float],
    size_xy: Tuple[float, float] = (0.58, 0.58),
    z_height: float = 0.52,
    n_bars: int = 5,
    pts_per_bar: int = 25,
    noise_sigma: float = 0.0,
    occlusion_ratio: float = 0.0,
    occlusion_mode: str = "band",
    visible_half: Optional[str] = None,
    n_outliers: int = 0,
    seed: int = 0,
) -> np.ndarray:
    """生成平放 5x5 网片三维点云。"""
    rng = np.random.default_rng(seed)
    lx, ly = float(size_xy[0]), float(size_xy[1])
    xs = np.linspace(-0.5 * lx, 0.5 * lx, n_bars)
    ys = np.linspace(-0.5 * ly, 0.5 * ly, n_bars)
    pts = []
    y_samples = np.linspace(-0.5 * ly, 0.5 * ly, pts_per_bar)
    for xv in xs:
        for yv in y_samples:
            pts.append((xv, yv, z_height))
    x_samples = np.linspace(-0.5 * lx, 0.5 * lx, pts_per_bar)
    for yv in ys:
        for xv in x_samples:
            pts.append((xv, yv, z_height))
    arr = np.asarray(pts, dtype=float)

    if visible_half == "near_x":
        arr = arr[arr[:, 0] <= 0.02]
    elif visible_half == "far_x":
        arr = arr[arr[:, 0] >= -0.02]
    elif visible_half == "near_y":
        arr = arr[arr[:, 1] <= 0.02]

    if occlusion_ratio > 0.0:
        if occlusion_mode == "band":
            # 沿 x 中间条带缺失约 occlusion_ratio，保留两边端点与边沿特征
            half_gap = 0.5 * lx * float(occlusion_ratio)
            arr = arr[(np.abs(arr[:, 0]) >= half_gap) | (np.abs(arr[:, 1]) >= 0.45 * ly)]
        else:
            keep = rng.random(arr.shape[0]) >= float(occlusion_ratio)
            arr = arr[keep]

    if noise_sigma > 0.0 and arr.shape[0] > 0:
        arr += rng.normal(0.0, noise_sigma, size=arr.shape)

    world = _rotate_translate_xy(arr, pose_xy_yaw)
    if n_outliers > 0:
        cx, cy = float(pose_xy_yaw[0]), float(pose_xy_yaw[1])
        out_pts = np.column_stack([
            cx + rng.uniform(-0.85, 0.85, size=n_outliers),
            cy + rng.uniform(-0.85, 0.85, size=n_outliers),
            rng.uniform(z_height - 0.04, z_height + 0.04, size=n_outliers),
        ])
        world = np.vstack([world, out_pts])
    return world
