"""L2 目标点云拟合与尺寸校验（纯 Python + NumPy，不依赖 rclpy）。

支持两类目标：
- ``TYPE_VERTICAL (0)``：竖放网片/竖面目标，高度带裁剪后投影到 XY 平面拟合直线段；
- ``TYPE_FLAT (1)``：平放网片/水平矩形目标，高度带裁剪后用最小周长+贴边度搜索拟合矩形。

坐标系约定：
- 所有输入点云与输出位姿均位于 ``odom``（或调用方统一的水平坐标系）；
- 竖放目标 ``target`` 坐标系：原点在网片水平中心，``+X`` 沿网片长度方向
  （与先验 ``rough_yaw`` 消歧），``+Y`` 垂直网面；
- 平放目标 ``target`` 坐标系：原点在网片水平中心，``+X/+Y`` 分别对应先验尺寸
  ``size_x / size_y``（方片由 ``rough_yaw`` 消歧）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .cloud_ops import crop_height_and_roi, denoise_xy
from .se2 import angle_diff, wrap_angle

TYPE_VERTICAL = 0
TYPE_FLAT = 1


@dataclass(frozen=True)
class TargetPriorSpec:
    """目标先验描述（对应 TargetPrior.msg）。"""

    target_type: int
    rough_x: float
    rough_y: float
    rough_yaw: float
    size_x: float
    size_y: float
    size_z: float = 0.0
    z_min: float = 0.05
    z_max: float = 0.80


@dataclass(frozen=True)
class SupportPriorSpec:
    """支撑结构外廓先验（对应 ``TargetSupportPrior.msg``）。

    几何模型：目标系下**同心双矩形面框**（内外框之间是环形实体）。
    外框面位于 ``±outer_half``、外法向朝外；内框面位于 ``±inner_half``、
    外法向朝中心。单框场景（只有外框）令 ``inner_half = 0``。
    """

    outer_half_x: float
    outer_half_y: float
    inner_half_x: float = 0.0
    inner_half_y: float = 0.0


@dataclass(frozen=True)
class FitParams:
    """目标拟合与尺寸校验参数（默认值均为假设值，实车需标定）。"""

    roi_margin_m: float = 0.65            # 假设值：先验外扩裁剪半径
    denoise_cell_m: float = 0.02          # 假设值：去噪栅格尺寸
    denoise_min_pts: int = 3              # 假设值：3x3 邻域最少点数
    ransac_thresh_m: float = 0.025        # 假设值：直线内点阈值
    ransac_iters: int = 200               # 假设值：确定性 RANSAC 迭代次数
    min_inliers: int = 15                 # 假设值：最少有效点数
    size_tol_ratio: float = 0.25          # 假设值：实测尺寸相对先验允许上浮比例
    # 平放专用尺寸上浮上限（实锤值）：平放网片躺在 4 个角墩上，深度相机视点低于
    # 网面 0.29 m，高度带必然同时收进角墩侧面/顶沿；角墩外缘 ±0.36 m 会把包围盒
    # 撑到 0.72 m（=1.24 倍先验），沿用 0.25 的上浮比例就会放行，拟合中心随即被
    # 角墩簇拉偏 0.10–0.42 m（M2-1 case_1 实测 103 帧回放复核）。
    # 真实网片外轮廓 0.575 m，噪声下干净帧实测跨度 ≤0.63 m，故 0.12 既拦得住
    # 角墩污染、又不会误杀正常帧。
    flat_size_tol_ratio: float = 0.12
    # 平放目标"表面层高度门"（通用，不含任何场景坐标）：
    # 平放目标自身是水平薄层，支撑结构（角墩/台车腿/悬挑梁）必在其**下方**且呈竖直面。
    # 实测（M2-1 case_1，103 帧真实点云）：先验高度带 0.45~0.60 内约 85% 的点是角墩
    # 竖直面（帧 16：131 点中 116 点 z<0.515），角墩外侧面 ±0.36 m 会把该侧边界外推
    # 7.2 cm，被遮挡侧网片最外筋线又丢失 6~23 cm，两侧同向把分位中点拉向相机侧
    # 0.10~0.13 m。因此按先验 size_z 只保留 [size_z-below, size_z+above] 的薄层，
    # 剔除下方支撑结构。剩余点数不足时回退全带（不饿死）。
    #
    # 【默认关闭 —— 派工单 #9 离线结论】门确实把裸分位中点误差压到 mean 0.093
    # （≤0.05 帧 25/58），但接进完整 `_fit_flat` 链路后：门剔掉角墩点后 v 轴可见跨度
    # 只剩 0.24~0.47 m（真实 0.577 m），永远达不到 partial_span_ratio*size 的"完整帧"
    # 判据 → 全部帧被标 partial → require_full_frame_for_lock 直接饿死（ok 帧 13→0）；
    # 即便放开完整帧要求，锁定误差仍为 0.128~0.140 m（差于关门基线 0.118 m）。
    # 机制保留可配，等总调度拍板（方案 A：支撑结构外廓先验）后再决定是否启用。
    flat_surface_layer_enable: bool = False
    flat_surface_layer_below_m: float = 0.005
    flat_surface_layer_above_m: float = 0.030
    flat_surface_layer_min_points: int = 12
    # ---- 支撑竖直面反推中心（方案 A，派工单 #11 第二段）----
    # 任务侧声明支撑外廓（TargetSupportPrior）时启用：把高度带内的支撑竖直面位置
    # 反推回目标中心，替代会被支撑结构撑大的包围盒中点。**未声明支撑的任务完全不受
    # 影响**（support=None 时 100% 走原有 _fit_flat）。
    # 103 帧离线门禁（scripts/flat_a_datadriven_p11.py）：正常先验与 M2-4 双向
    # ±0.30 m/+15° 扰动先验下 tracker 锁定误差均 0.004 m；放宽搜索包络后
    # ±0.60 m/±30° 压力先验 0.010 m，均无饿死。
    support_path_enable: bool = True
    support_min_support_pts: int = 20   # 支撑高度带内最少点数
    support_min_face_pts: int = 8       # 单个竖直面峰最少点数
    support_face_tol_m: float = 0.03    # 峰与声明面位置匹配容差
    support_bin_m: float = 0.02         # 投影直方图 bin 宽
    support_peak_sharp: float = 0.60    # 峰尖锐度下限（±1.5 bin 点数 / ±0.06 m 点数）
    support_min_face_zspan_m: float = 0.02  # 峰内点 z 向跨度下限（剔水平面）
    support_normal_radius_m: float = 0.06   # 局部法向估计半径
    # 鲁棒搜索包络：near_window ≥ |先验误差| + outer_half、c_range ≥ |先验误差|、
    # ROI 需覆盖 outer_half。缺省值覆盖 ±0.60 m / ±30° 先验误差。
    support_near_window_m: float = 1.20
    support_c_range_m: float = 0.90
    support_roi_extra_m: float = 0.36
    support_min_yaw_margin: float = 1.15   # 朝向尖峰度显著性门（最优/次优）
    support_low_speed_v: float = 0.05      # 低速门控：|v| 上限 m/s
    support_low_speed_w: float = 0.10      # 低速门控：|ω| 上限 rad/s
    support_confidence: float = 0.80       # 支撑反推观测的置信度（离线门禁同值）
    support_consistency_check_enable: bool = False  # 表面拟合一致性告警（额外 CPU，默认关）
    support_consistency_warn_m: float = 0.30       # 表面拟合与支撑反推差值告警门限
    min_visible_ratio: float = 0.40       # 假设值：最少可见长度占比（<0.4 判为看不清）
    partial_span_ratio: float = 0.88      # 假设值：低于该比例判为局部遮挡/只看到一半
    max_thickness_margin_m: float = 0.10  # 假设值：竖放目标法向厚度允许余量
    max_segment_gap_m: float = 0.28       # 假设值：沿线断续超过该间距视为离群尾段
    edge_band_m: float = 0.03             # 假设值：矩形贴边奖励带宽
    # 竖放多候选剥离与先验门限（假设值）：稀疏点云下单次 RANSAC 会直接抓点数
    # 更多的背景墙（实验室北墙距竖放网片约 0.87 m），剥离出多条候选直线后再用
    # 先验距离把墙筛掉，避免把墙当成目标锁定。
    prior_gate_normal_m: float = 0.45     # 假设值：候选直线到先验点的法向距离上限
    prior_gate_center_m: float = 0.70     # 假设值：候选中心到先验点的平面距离上限
    max_line_candidates: int = 6          # 假设值：最多剥离的候选直线条数
    base_sigma_xy_m: float = 0.015        # 假设值：基础位置标准差
    base_sigma_yaw_rad: float = 0.015     # 假设值：基础航向标准差
    seed: int = 42


@dataclass(frozen=True)
class FitResult:
    """单帧目标拟合结果。"""

    ok: bool
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    confidence: float = 0.0
    span_x: float = 0.0
    span_y: float = 0.0
    n_inliers: int = 0
    var_xy: float = 1.0
    var_yaw: float = 1.0
    partial: bool = False
    reason: str = ""


def _fail(reason: str, n_inliers: int = 0) -> FitResult:
    return FitResult(ok=False, n_inliers=n_inliers, reason=reason)


def _trim_1d_outliers(vals: np.ndarray, max_gap: float,
                      prior_val: float) -> np.ndarray:
    """把一维投影按最大间隙切分成连通段，剔除孤立噪点段。"""
    if vals.size <= 3:
        return vals
    order = np.argsort(vals)
    sorted_v = vals[order]
    diffs = np.diff(sorted_v)
    splits = np.where(diffs > max_gap)[0]
    if splits.size == 0:
        return sorted_v
    segments = np.split(sorted_v, splits + 1)
    # 优先选点数多且靠近先验的段
    best = max(
        segments,
        key=lambda seg: (
            seg.size,
            -abs(0.5 * (float(seg[0]) + float(seg[-1])) - prior_val),
        ),
    )
    return best


def _disambiguate_half_center(
    lo: float,
    hi: float,
    prior_len: float,
    prior_coord: float,
    sensor_coord: Optional[float] = None,
    fg_coords: Optional[np.ndarray] = None,
) -> float:
    """仅看到一半（span < partial_span_ratio * L）时恢复中心坐标。

    优先级：
    1. 若前景点 ``fg_coords`` 明显集中在近某侧，说明该侧被遮挡，中心朝该侧外推；
    2. 若提供了传感器位置 ``sensor_coord``，传感器在 ``lo`` 侧则远端 ``+`` 侧被遮/出界，
       从 ``lo`` 往外推半长；反之从 ``hi`` 往内推半长；
    3. 否则选更接近先验坐标 ``prior_coord`` 的一端。
    """
    half = 0.5 * prior_len
    cand_from_lo = lo + half
    cand_from_hi = hi - half

    if fg_coords is not None and fg_coords.size >= 3:
        mid = 0.5 * (lo + hi)
        n_lo = int(np.sum(fg_coords < mid))
        n_hi = int(np.sum(fg_coords > mid))
        if n_lo > n_hi + 2:
            return cand_from_hi
        if n_hi > n_lo + 2:
            return cand_from_lo

    if sensor_coord is not None:
        margin = 0.05
        if sensor_coord < lo - margin:
            return cand_from_lo
        if sensor_coord > hi + margin:
            return cand_from_hi

    if abs(cand_from_lo - prior_coord) <= abs(cand_from_hi - prior_coord):
        return cand_from_lo
    return cand_from_hi


def _foreground_blocker_along_axes(
    raw_xy: np.ndarray,
    origin_xy: Tuple[float, float],
    yaw: float,
    u_lo: float,
    u_hi: float,
    v_lo: float,
    v_hi: float,
    sensor_xy: Optional[Tuple[float, float]],
) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
    """找出位于传感器与目标之间（近端遮挡物）的点的局部坐标。"""
    if sensor_xy is None or raw_xy.size == 0:
        return None, None
    c, s = math.cos(yaw), math.sin(yaw)
    dx = raw_xy[:, 0] - origin_xy[0]
    dy = raw_xy[:, 1] - origin_xy[1]
    u = c * dx + s * dy
    v = -s * dx + c * dy

    sx = sensor_xy[0] - origin_xy[0]
    sy = sensor_xy[1] - origin_xy[1]
    su = c * sx + s * sy
    sv = -s * sx + c * sy

    du = raw_xy[:, 0] - sensor_xy[0]
    dy_s = raw_xy[:, 1] - sensor_xy[1]
    dist_pts = np.hypot(du, dy_s)
    center_u = 0.5 * (u_lo + u_hi)
    center_v = 0.5 * (v_lo + v_hi)
    dist_target = math.hypot(su - center_u, sv - center_v)
    # 位于传感器和目标之间、且不在目标盒自身内部的前景点
    in_front = dist_pts < max(0.05, dist_target - 0.12)
    outside_box = (
        (u < u_lo - 0.04) | (u > u_hi + 0.04)
        | (v < v_lo - 0.04) | (v > v_hi + 0.04)
    )
    fg = in_front & outside_box
    if not np.any(fg):
        return None, None
    return u[fg], v[fg]


def _ransac_best_line(pts_xy: np.ndarray, params: FitParams,
                      rng: np.random.Generator):
    """在给定点集上跑一次确定性 RANSAC，返回 (布尔内点掩码, 内点数)。"""
    n_pts = pts_xy.shape[0]
    if n_pts < 2:
        return None, 0
    best_inliers = None
    best_count = 0
    for _ in range(params.ransac_iters):
        i, j = rng.choice(n_pts, size=2, replace=False)
        p1, p2 = pts_xy[i], pts_xy[j]
        vec = p2 - p1
        norm = float(math.hypot(vec[0], vec[1]))
        if norm < 0.08:
            continue
        nx, ny = -vec[1] / norm, vec[0] / norm
        dist = np.abs((pts_xy[:, 0] - p1[0]) * nx + (pts_xy[:, 1] - p1[1]) * ny)
        mask = dist <= params.ransac_thresh_m
        cnt = int(np.sum(mask))
        if cnt > best_count:
            best_count = cnt
            best_inliers = mask
    return best_inliers, best_count


def _line_candidates(pts_xy: np.ndarray, params: FitParams):
    """RANSAC + 剥离：逐条抽出最强直线，返回原索引空间上的布尔掩码列表。

    稀疏点云且目标后方有实心墙时，单次 RANSAC 会直接抓到点数更多的墙
    （实验室北墙距竖放网片约 0.87 m）。剥离后目标网片会作为后续候选出现，
    再由先验距离门限把墙筛掉，避免把背景墙当成目标锁定。
    """
    rng = np.random.default_rng(params.seed)
    remaining = np.ones(pts_xy.shape[0], dtype=bool)
    candidates = []
    for _ in range(max(1, int(params.max_line_candidates))):
        idx = np.flatnonzero(remaining)
        if idx.size < params.min_inliers:
            break
        local_mask, count = _ransac_best_line(pts_xy[idx], params, rng)
        if local_mask is None or count < params.min_inliers:
            break
        mask = np.zeros(pts_xy.shape[0], dtype=bool)
        mask[idx[local_mask]] = True
        candidates.append(mask)
        remaining &= ~mask
    return candidates


def _vertical_from_inliers(
    raw_xy: np.ndarray,
    inliers: np.ndarray,
    prior: TargetPriorSpec,
    params: FitParams,
    sensor_xy: Optional[Tuple[float, float]],
) -> FitResult:
    """由一组直线内点拟合竖放目标位姿，带先验门限与尺寸校验。"""
    n_inliers = int(inliers.shape[0])
    # Total Least Squares (SVD) 精修直线方向
    mean_xy = np.mean(inliers, axis=0)
    centered = inliers - mean_xy
    _, _, vt = np.linalg.svd(centered, full_matrices=False)
    dir_vec = vt[0]
    raw_yaw = math.atan2(float(dir_vec[1]), float(dir_vec[0]))
    yaw_a = wrap_angle(raw_yaw)
    yaw_b = wrap_angle(raw_yaw + math.pi)
    yaw = yaw_a if abs(angle_diff(yaw_a, prior.rough_yaw)) <= abs(angle_diff(yaw_b, prior.rough_yaw)) else yaw_b

    u_hat = np.array([math.cos(yaw), math.sin(yaw)], dtype=float)
    v_hat = np.array([-math.sin(yaw), math.cos(yaw)], dtype=float)
    u_all = centered @ u_hat
    v_all = centered @ v_hat

    prior_rel = np.array([prior.rough_x, prior.rough_y], dtype=float) - mean_xy
    # 先验门限（法向）：候选直线到先验点的垂直距离超限，说明拟合到的是
    # 背景墙/柜体而不是先验附近的目标。
    v_prior = float(prior_rel @ v_hat)
    if abs(v_prior) > params.prior_gate_normal_m:
        return _fail(
            "竖放候选偏离先验法向: %.3f m > %.3f m"
            % (abs(v_prior), params.prior_gate_normal_m),
            n_inliers,
        )

    # 厚度检查
    thickness = float(np.percentile(v_all, 95) - np.percentile(v_all, 5))
    max_thick = max(prior.size_y, 0.04) + params.max_thickness_margin_m
    if thickness > max_thick:
        return _fail(
            "竖放目标法向厚度过大: %.3f m > %.3f m" % (thickness, max_thick),
            n_inliers,
        )

    u_prior = float(prior_rel @ u_hat)
    u_seg = _trim_1d_outliers(u_all, params.max_segment_gap_m, u_prior)
    if u_seg.size < params.min_inliers:
        return _fail("竖放目标主段点数不足: %d" % u_seg.size, int(u_seg.size))

    u_lo = float(np.percentile(u_seg, 1))
    u_hi = float(np.percentile(u_seg, 99))
    span_u = max(0.0, u_hi - u_lo)

    max_len = prior.size_x * (1.0 + params.size_tol_ratio)
    min_len = prior.size_x * params.min_visible_ratio
    if span_u > max_len:
        return _fail(
            "竖放目标长度超限: %.3f m > %.3f m" % (span_u, max_len),
            int(u_seg.size),
        )
    if span_u < min_len:
        return _fail(
            "竖放目标可见长度不足: %.3f m < %.3f m" % (span_u, min_len),
            int(u_seg.size),
        )

    partial = span_u < prior.size_x * params.partial_span_ratio
    if not partial:
        u_c = 0.5 * (u_lo + u_hi)
    else:
        su = None
        if sensor_xy is not None:
            s_rel = np.array(sensor_xy, dtype=float) - mean_xy
            su = float(s_rel @ u_hat)
        fg_u, _ = _foreground_blocker_along_axes(
            raw_xy, (float(mean_xy[0]), float(mean_xy[1])), yaw,
            u_lo, u_hi, -0.05, 0.05, sensor_xy,
        )
        u_c = _disambiguate_half_center(
            u_lo, u_hi, prior.size_x, u_prior, sensor_coord=su, fg_coords=fg_u,
        )
    v_c = float(np.median(v_all))
    center_xy = mean_xy + u_c * u_hat + v_c * v_hat

    # 先验门限（中心）：法向已过门限，但中心仍可能沿墙滑到先验之外很远处。
    center_dist = float(math.hypot(float(center_xy[0]) - prior.rough_x,
                                   float(center_xy[1]) - prior.rough_y))
    if center_dist > params.prior_gate_center_m:
        return _fail(
            "竖放候选中心偏离先验: %.3f m > %.3f m"
            % (center_dist, params.prior_gate_center_m),
            int(u_seg.size),
        )

    vis_ratio = min(1.0, span_u / max(1e-6, prior.size_x))
    rms_v = float(np.sqrt(np.mean((v_all - v_c) ** 2)))
    conf = float(np.clip(0.55 * vis_ratio + 0.45 * math.exp(-rms_v / 0.03), 0.1, 1.0))
    scale = 1.6 if partial else 1.0
    var_xy = (params.base_sigma_xy_m * scale / max(0.5, vis_ratio)) ** 2
    var_yaw = (params.base_sigma_yaw_rad * scale / max(0.5, vis_ratio)) ** 2
    return FitResult(
        ok=True,
        x=float(center_xy[0]),
        y=float(center_xy[1]),
        yaw=float(yaw),
        confidence=conf,
        span_x=span_u,
        span_y=thickness,
        n_inliers=int(u_seg.size),
        var_xy=float(var_xy),
        var_yaw=float(var_yaw),
        partial=partial,
        reason="ok" if not partial else "ok_partial",
    )


def _fit_vertical(
    pts_xy: np.ndarray,
    raw_xy: np.ndarray,
    prior: TargetPriorSpec,
    params: FitParams,
    sensor_xy: Optional[Tuple[float, float]],
) -> FitResult:
    """竖放目标：多候选直线剥离 + 先验距离门限后择优。

    逐条剥离最强直线，每个候选都过一遍先验门限与尺寸校验；通过者按内点数
    择优（内点相同时取更靠近先验的）。全部候选都被门限/尺寸否掉时，返回内点
    最多的失败原因，便于事后定位是“没看到目标”还是“看到了但被判为背景”。
    """
    n_pts = pts_xy.shape[0]
    if n_pts < params.min_inliers:
        return _fail("竖放目标裁剪后点数不足: %d < %d" % (n_pts, params.min_inliers), n_pts)

    candidates = _line_candidates(pts_xy, params)
    if not candidates:
        return _fail(
            "竖放目标 RANSAC 内点不足: 0 < %d" % params.min_inliers, 0)

    best = None
    best_key = None
    fallback = None
    for mask in candidates:
        res = _vertical_from_inliers(raw_xy, pts_xy[mask], prior, params, sensor_xy)
        if res.ok:
            key = (-res.n_inliers,
                   math.hypot(res.x - prior.rough_x, res.y - prior.rough_y))
            if best_key is None or key < best_key:
                best, best_key = res, key
        elif fallback is None or res.n_inliers > fallback.n_inliers:
            fallback = res

    if best is not None:
        return best
    if fallback is not None:
        return fallback
    return _fail("竖放目标无可用候选直线", 0)


def _rectangle_score(pts_centered: np.ndarray, angles: np.ndarray,
                     edge_band: float) -> np.ndarray:
    """向量化最小周长 + 贴边率评分（越小越好）。

    与 PCA 不同，最小外接矩形周长在真实轴向处有尖锐极小值，对正方形 (0.58x0.58)、
    L 形半遮挡以及 5x5 网格都能准确锁定边缘朝向。
    """
    cos_a = np.cos(angles)
    sin_a = np.sin(angles)
    # pts_centered: (N, 2); u, v: (A, N)
    x = pts_centered[:, 0]
    y = pts_centered[:, 1]
    u = cos_a[:, None] * x[None, :] + sin_a[:, None] * y[None, :]
    v = -sin_a[:, None] * x[None, :] + cos_a[:, None] * y[None, :]

    u_lo = np.percentile(u, 1.0, axis=1)
    u_hi = np.percentile(u, 99.0, axis=1)
    v_lo = np.percentile(v, 1.0, axis=1)
    v_hi = np.percentile(v, 99.0, axis=1)

    perimeter = (u_hi - u_lo) + (v_hi - v_lo)
    on_edge = (
        (np.abs(u - u_lo[:, None]) <= edge_band)
        | (np.abs(u - u_hi[:, None]) <= edge_band)
        | (np.abs(v - v_lo[:, None]) <= edge_band)
        | (np.abs(v - v_hi[:, None]) <= edge_band)
    )
    edge_frac = np.mean(on_edge, axis=1)
    return perimeter - 0.08 * edge_frac


def _fit_flat(
    pts_xy: np.ndarray,
    raw_xy: np.ndarray,
    prior: TargetPriorSpec,
    params: FitParams,
    sensor_xy: Optional[Tuple[float, float]],
) -> FitResult:
    n_pts = pts_xy.shape[0]
    if n_pts < params.min_inliers:
        return _fail("平放目标裁剪后点数不足: %d < %d" % (n_pts, params.min_inliers), n_pts)

    mean_xy = np.mean(pts_xy, axis=0)
    centered = pts_xy - mean_xy

    # 粗搜 [-pi/4, pi/4)（0.25° 步长，360 档）
    coarse_angles = np.linspace(-0.25 * math.pi, 0.25 * math.pi, 360, endpoint=False)
    coarse_scores = _rectangle_score(centered, coarse_angles, params.edge_band_m)
    top_idx = np.argsort(coarse_scores)[:3]

    # 在前 3 个粗候选附近细搜 ±1.0°（0.02° 步长）
    fine_chunks = []
    for idx in top_idx:
        a0 = float(coarse_angles[idx])
        fine_chunks.append(np.linspace(a0 - math.radians(1.0), a0 + math.radians(1.0), 101))
    fine_angles = np.concatenate(fine_chunks)
    fine_scores = _rectangle_score(centered, fine_angles, params.edge_band_m)
    theta_opt = float(fine_angles[int(np.argmin(fine_scores))])

    # 在 4 个 90° 对称朝向中结合长宽比与 rough_yaw 消歧
    candidates = [wrap_angle(theta_opt + k * 0.5 * math.pi) for k in range(4)]
    is_square = abs(prior.size_x - prior.size_y) <= 0.05

    def _bounds_for_yaw(yaw_val: float):
        uh = np.array([math.cos(yaw_val), math.sin(yaw_val)], dtype=float)
        vh = np.array([-math.sin(yaw_val), math.cos(yaw_val)], dtype=float)
        u_proj = centered @ uh
        v_proj = centered @ vh
        u_s = _trim_1d_outliers(u_proj, params.max_segment_gap_m,
                                float((np.array([prior.rough_x, prior.rough_y]) - mean_xy) @ uh))
        v_s = _trim_1d_outliers(v_proj, params.max_segment_gap_m,
                                float((np.array([prior.rough_x, prior.rough_y]) - mean_xy) @ vh))
        ul, uhi = float(np.percentile(u_s, 1)), float(np.percentile(u_s, 99))
        vl, vhi = float(np.percentile(v_s, 1)), float(np.percentile(v_s, 99))
        return uh, vh, ul, uhi, vl, vhi, u_proj, v_proj

    if is_square:
        yaw = min(candidates, key=lambda a: abs(angle_diff(a, prior.rough_yaw)))
        u_hat, v_hat, u_lo, u_hi, v_lo, v_hi, u_proj, v_proj = _bounds_for_yaw(yaw)
    else:
        prior_x_ge_y = prior.size_x >= prior.size_y
        scored = []
        for a in candidates:
            uh, vh, ul, uhi, vl, vhi, up, vp = _bounds_for_yaw(a)
            su, sv = uhi - ul, vhi - vl
            # 长短轴一致优先，再按 rough_yaw 消歧
            aspect_match = (su >= sv) == prior_x_ge_y
            scored.append((0 if aspect_match else 1, abs(angle_diff(a, prior.rough_yaw)),
                           a, uh, vh, ul, uhi, vl, vhi, up, vp))
        scored.sort(key=lambda item: (item[0], item[1]))
        _, _, yaw, u_hat, v_hat, u_lo, u_hi, v_lo, v_hi, u_proj, v_proj = scored[0]

    span_u = max(0.0, u_hi - u_lo)
    span_v = max(0.0, v_hi - v_lo)

    # 尺寸校验：平放用更紧的上浮比例，把"网片 + 角墩"合成出来的胖包围盒挡在门外。
    tol_ratio = params.flat_size_tol_ratio
    max_u = prior.size_x * (1.0 + tol_ratio)
    max_v = prior.size_y * (1.0 + tol_ratio)
    if span_u > max_u or span_v > max_v:
        return _fail(
            "平放目标尺寸超限（疑似混入角墩/支撑块）: (%.3f, %.3f) > (%.3f, %.3f)"
            % (span_u, span_v, max_u, max_v),
            n_pts,
        )
    min_u = prior.size_x * params.min_visible_ratio
    min_v = prior.size_y * params.min_visible_ratio
    if span_u < min_u or span_v < min_v:
        return _fail(
            "平放目标可见尺寸不足: (%.3f, %.3f) < (%.3f, %.3f)"
            % (span_u, span_v, min_u, min_v),
            n_pts,
        )

    full_u = span_u >= prior.size_x * params.partial_span_ratio
    full_v = span_v >= prior.size_y * params.partial_span_ratio
    if not full_u and not full_v:
        return _fail(
            "平放目标两轴同时残缺过多，无法可靠校验尺寸: (%.3f, %.3f)"
            % (span_u, span_v),
            n_pts,
        )

    prior_rel = np.array([prior.rough_x, prior.rough_y], dtype=float) - mean_xy
    u_prior = float(prior_rel @ u_hat)
    v_prior = float(prior_rel @ v_hat)

    su_coord = sv_coord = None
    if sensor_xy is not None:
        s_rel = np.array(sensor_xy, dtype=float) - mean_xy
        su_coord = float(s_rel @ u_hat)
        sv_coord = float(s_rel @ v_hat)

    fg_u, fg_v = _foreground_blocker_along_axes(
        raw_xy, (float(mean_xy[0]), float(mean_xy[1])), yaw,
        u_lo, u_hi, v_lo, v_hi, sensor_xy,
    )

    if full_u:
        u_c = 0.5 * (u_lo + u_hi)
    else:
        u_c = _disambiguate_half_center(
            u_lo, u_hi, prior.size_x, u_prior, sensor_coord=su_coord, fg_coords=fg_u,
        )

    if full_v:
        v_c = 0.5 * (v_lo + v_hi)
    else:
        v_c = _disambiguate_half_center(
            v_lo, v_hi, prior.size_y, v_prior, sensor_coord=sv_coord, fg_coords=fg_v,
        )

    center_xy = mean_xy + u_c * u_hat + v_c * v_hat
    partial = not (full_u and full_v)

    in_box = (
        (u_proj >= u_lo - 0.03) & (u_proj <= u_hi + 0.03)
        & (v_proj >= v_lo - 0.03) & (v_proj <= v_hi + 0.03)
    )
    n_inliers = int(np.sum(in_box))
    vis_ratio = min(
        1.0,
        0.5 * (span_u / max(1e-6, prior.size_x) + span_v / max(1e-6, prior.size_y)),
    )
    conf = float(np.clip(0.35 + 0.65 * vis_ratio, 0.1, 1.0))
    scale = 1.5 if partial else 1.0
    var_xy = (params.base_sigma_xy_m * scale / max(0.5, vis_ratio)) ** 2
    var_yaw = (params.base_sigma_yaw_rad * scale / max(0.5, vis_ratio)) ** 2

    return FitResult(
        ok=True,
        x=float(center_xy[0]),
        y=float(center_xy[1]),
        yaw=float(yaw),
        confidence=conf,
        span_x=span_u,
        span_y=span_v,
        n_inliers=n_inliers,
        var_xy=float(var_xy),
        var_yaw=float(var_yaw),
        partial=partial,
        reason="ok" if not partial else "ok_partial",
    )


def _flat_surface_layer(
    cropped: np.ndarray,
    prior: TargetPriorSpec,
    params: FitParams,
) -> np.ndarray:
    """平放目标表面层高度门：只保留先验 ``size_z`` 附近的薄层，剔除下方支撑结构。

    通用原理：平放目标自身表面是水平薄层，支撑结构（角墩/台车腿/悬挑梁）一定在它
    下方且呈竖直面。门内点数不足 ``flat_surface_layer_min_points`` 时原样返回全带，
    保证不会因为高度门饿死（远处稀疏帧尤其重要）。
    """
    if not params.flat_surface_layer_enable or prior.size_z <= 0.0:
        return cropped
    if cropped.shape[0] == 0:
        return cropped
    z = cropped[:, 2]
    lo = float(prior.size_z) - float(params.flat_surface_layer_below_m)
    hi = float(prior.size_z) + float(params.flat_surface_layer_above_m)
    mask = (z >= lo) & (z <= hi)
    min_keep = max(int(params.flat_surface_layer_min_points), int(params.min_inliers))
    if int(np.sum(mask)) < min_keep:
        return cropped
    return cropped[mask]


def support_speed_ok(speed_v: float, speed_w: float, params: FitParams) -> bool:
    """低速门控：只有 ``|v| < support_low_speed_v`` 且 ``|ω| < support_low_speed_w`` 的帧
    才允许支撑反推观测参与锁定/锁后更新。

    103 帧离线对照：关闭该门控后首锁 idx 7、锁定误差 0.097 / 末帧 0.064（运动帧在
    掠射角下的面归属不稳）；开启后锁定误差 0.004。
    """
    return (abs(float(speed_v)) < float(params.support_low_speed_v)
            and abs(float(speed_w)) < float(params.support_low_speed_w))


def _support_faces(outer: float, inner: float):
    """同心双矩形（环形实体）的可见面列表：[(偏移 a, 外法向符号 n)]。"""
    faces = [(-float(outer), -1.0), (float(outer), 1.0)]
    if float(inner) > 1e-6:
        faces += [(-float(inner), 1.0), (float(inner), -1.0)]
    return faces


def _estimate_support_yaw(xy: np.ndarray, rough_yaw: float, bin_m: float,
                          n_steps: int = 180):
    """数据驱动主轴：最大化 (u, v) 投影直方图尖峰度，再用 rough_yaw 做 90° 消歧。

    返回 ``(yaw, sharpness, margin)``；``margin`` = 最优尖峰度 / 距最优 >10° 的次优
    尖峰度，用来判断朝向是否可信（只看到一两个残缺竖直面时尖峰度曲线变平，margin→1）。
    """
    thetas = np.linspace(0.0, 0.5 * math.pi, n_steps, endpoint=False)
    sharps = np.zeros(n_steps)
    for i, th in enumerate(thetas):
        c, s = math.cos(th), math.sin(th)
        u = c * xy[:, 0] + s * xy[:, 1]
        v = -s * xy[:, 0] + c * xy[:, 1]
        sharp = 0.0
        for proj in (u, v):
            lo, hi = float(proj.min()), float(proj.max())
            if hi - lo < bin_m:
                continue
            nb = int((hi - lo) / bin_m) + 1
            cnt = np.bincount(np.floor((proj - lo) / bin_m).astype(int), minlength=nb)
            sharp += float(np.sum(cnt.astype(float) ** 2))
        sharps[i] = sharp
    i_best = int(np.argmax(sharps))
    theta = float(thetas[i_best])
    d = np.abs(thetas - theta)
    d = np.minimum(d, 0.5 * math.pi - d)
    far = d > math.radians(10.0)
    second = float(sharps[far].max()) if np.any(far) else 0.0
    margin = float(sharps[i_best] / second) if second > 0.0 else float("inf")
    cands = [wrap_angle(theta + k * 0.5 * math.pi) for k in range(4)]
    yaw = min(cands, key=lambda a: abs(wrap_angle(a - rough_yaw)))
    return yaw, float(sharps[i_best]), margin


def _classify_support_faces(xyz: np.ndarray, u_hat: np.ndarray, v_hat: np.ndarray,
                            radius: float) -> np.ndarray:
    """按局部法向把支撑点分成"u 向竖直面 / v 向竖直面"两族（正交平面聚类）。

    这是逐轴峰检测能否成立的前提：**u 向竖直面在 v 轴上是一段 0.2 m 宽的平台**，
    不先分族就会把平台边缘误当成 v 向面峰，产生"同一帧多个等票解"的简并
    （#11 第一段实测：靠先验破平局 → M2-4 扰动先验下锁定误差 0.173 m）。
    判据（纯几何、无场景硬编码）：邻域点数 ≥5 且协方差次小特征值 ≥3×最小特征值
    （平面性）、法向 |n_z| ≤ 0.5（竖直面）、水平法向与轴夹角余弦 ≥ 0.7。
    返回 label：0=不可用，1=u 向竖直面，2=v 向竖直面。
    """
    n = xyz.shape[0]
    lab = np.zeros(n, dtype=np.int8)
    if n < 5:
        return lab
    r2 = float(radius) * float(radius)
    chunk = 256                      # 分块算距离矩阵，避免大点云一次性吃内存
    for start in range(0, n, chunk):
        stop = min(n, start + chunk)
        d2 = ((xyz[start:stop, None, :] - xyz[None, :, :]) ** 2).sum(-1)
        for local_i in range(stop - start):
            idx = np.flatnonzero(d2[local_i] <= r2)
            if idx.size < 5:
                continue
            pts = xyz[idx]
            centered = pts - pts.mean(0)
            w, vec = np.linalg.eigh(centered.T @ centered / idx.size)
            if w[1] < 3.0 * max(w[0], 1e-12):
                continue              # 线状/散点：法向不可定
            nv = vec[:, 0]
            if abs(nv[2]) > 0.5:
                continue              # 水平面（顶面）
            h = nv[:2] / max(1e-9, float(np.linalg.norm(nv[:2])))
            if abs(h @ u_hat) >= 0.7:
                lab[start + local_i] = 1
            elif abs(h @ v_hat) >= 0.7:
                lab[start + local_i] = 2
    return lab


def _support_hough_center(proj: np.ndarray, z: np.ndarray, faces, c_prior: float,
                          cam_proj: float, params: FitParams):
    """一维投票 + 面法向可见性约束：检出峰 × 声明面偏移 → 候选中心。

    ``faces`` 为 [(偏移 a, 外法向符号 n)]。只有相机位于面外法向一侧
    （``n*(cam_proj-(c0+a)) > 0``）该面才计票——这条纯几何约束破除"中心平移后仍能
    匹配"的简并。峰必须尖锐且 z 向有跨度（剔水平面/平台伪峰）。

    返回 ``(候选中心列表, 最高票数)`` 或 None；候选列表可能含互相竞争的解，
    由调用方用表面层粗中心判别，判别不开则整帧不产出。
    """
    min_pts = int(params.support_min_face_pts)
    bin_m = float(params.support_bin_m)
    tol = float(params.support_face_tol_m)
    if proj.size < min_pts:
        return None
    keep = np.abs(proj - c_prior) <= float(params.support_near_window_m)
    proj = proj[keep]
    z = z[keep]
    if proj.size < min_pts:
        return None
    lo, hi = float(proj.min()), float(proj.max())
    nb = int((hi - lo) / bin_m) + 1
    cnt = np.bincount(np.floor((proj - lo) / bin_m).astype(int), minlength=nb)
    peaks = []
    for b in range(nb):
        if cnt[b] < min_pts:
            continue
        left = cnt[b - 1] if b > 0 else 0
        right = cnt[b + 1] if b < nb - 1 else 0
        if cnt[b] >= left and cnt[b] >= right:
            centre = lo + (b + 0.5) * bin_m
            narrow = np.abs(proj - centre) <= 1.5 * bin_m
            if int(narrow.sum()) < min_pts:
                continue
            med = float(np.median(proj[narrow]))
            narrow = np.abs(proj - med) <= 1.5 * bin_m
            wide = np.abs(proj - med) <= 0.06
            if int(narrow.sum()) < float(params.support_peak_sharp) * int(wide.sum()):
                continue              # 平台状伪峰
            zz = z[narrow]
            if float(np.percentile(zz, 95) - np.percentile(zz, 5)) < float(
                    params.support_min_face_zspan_m):
                continue              # z 向无跨度 → 水平面
            peaks.append(med)
    if not peaks:
        return None

    step = 0.005
    c_range = float(params.support_c_range_m)
    scored = []
    for c0 in np.arange(c_prior - c_range, c_prior + c_range + 1e-9, step):
        votes = 0
        for a, n in faces:
            pos = c0 + a
            if n * (cam_proj - pos) <= 0.0:      # 相机不在该面外法向一侧 → 不可见
                continue
            for pk in peaks:
                if abs(pk - pos) <= tol:
                    votes += 1
                    break
        scored.append((votes, float(c0)))
    max_votes = max(s[0] for s in scored)
    if max_votes == 0:
        return None

    refined = []
    for votes, c0 in scored:
        if votes != max_votes:
            continue
        ests = []
        used = []
        for a, n in faces:
            pos = c0 + a
            if n * (cam_proj - pos) <= 0.0:
                continue
            near = np.abs(proj - pos) <= tol
            if int(near.sum()) < min_pts:
                continue
            ests.append(float(np.median(proj[near])) - a)
            used.append((float(a), int(near.sum())))
        if ests:
            refined.append((float(np.median(ests)), used))
    if not refined:
        return None
    refined.sort(key=lambda t: t[0])
    clusters = [[refined[0]]]
    for c, used in refined[1:]:
        if c - clusters[-1][-1][0] <= 0.05:
            clusters[-1].append((c, used))
        else:
            clusters.append([(c, used)])
    out = []
    for cl in clusters:
        cs = [c for c, _ in cl]
        out.append((float(np.median(cs)), cl[len(cl) // 2][1]))
    return out, max_votes


def _surface_coarse_mid(cropped: np.ndarray, u_hat: np.ndarray, v_hat: np.ndarray,
                        size_z: float):
    """表面层粗中心（**只用于在竞争解之间判别，不作为测量值**）。"""
    surf = cropped[cropped[:, 2] >= float(size_z) - 0.005]
    if surf.shape[0] < 12:
        return None
    u = surf[:, :2] @ u_hat
    v = surf[:, :2] @ v_hat
    return (0.5 * (float(np.percentile(u, 1)) + float(np.percentile(u, 99))),
            0.5 * (float(np.percentile(v, 1)) + float(np.percentile(v, 99))))


def _pick_support_candidate(cands, coarse):
    """在竞争解中选与表面层粗中心最接近者；分不开（差 < 0.05 m）返回 None。"""
    if len(cands) == 1:
        return cands[0]
    if coarse is None:
        return None
    ranked = sorted(cands, key=lambda t: abs(t[0] - coarse))
    if abs(ranked[0][0] - coarse) + 0.05 <= abs(ranked[1][0] - coarse):
        return ranked[0]
    return None


def fit_support_center(
    cropped: np.ndarray,
    prior: TargetPriorSpec,
    support: SupportPriorSpec,
    params: FitParams,
    sensor_xy: Optional[Tuple[float, float]],
):
    """由支撑竖直面位置反推目标中心：返回 ``(center_xy, yaw, info)`` 或 None。

    None 表示"声明了支撑但本帧检不出可用的竖直面组合"，调用方必须返回
    ``ok=False`` 让 tracker 保持锁定，**绝不退化去锁表面残片**。
    """
    if sensor_xy is None:
        return None                 # 面法向可见性约束需要传感器位置
    support_pts = cropped[cropped[:, 2] < float(prior.size_z) - 0.005]
    if support_pts.shape[0] < int(params.support_min_support_pts):
        return None
    xy = support_pts[:, :2]
    yaw, sharp, margin = _estimate_support_yaw(xy, prior.rough_yaw,
                                               float(params.support_bin_m))
    if margin < float(params.support_min_yaw_margin):
        return None
    c, s = math.cos(yaw), math.sin(yaw)
    u_hat = np.array([c, s], dtype=float)
    v_hat = np.array([-s, c], dtype=float)
    lab = _classify_support_faces(support_pts, u_hat, v_hat,
                                 float(params.support_normal_radius_m))
    pts_u = support_pts[lab == 1]
    pts_v = support_pts[lab == 2]
    cam = np.asarray(sensor_xy, dtype=float)
    cam_u = float(cam @ u_hat)
    cam_v = float(cam @ v_hat)
    prior_xy = np.array([prior.rough_x, prior.rough_y], dtype=float)
    c_u_prior = float(prior_xy @ u_hat)
    c_v_prior = float(prior_xy @ v_hat)
    faces_u = _support_faces(support.outer_half_x, support.inner_half_x)
    faces_v = _support_faces(support.outer_half_y, support.inner_half_y)
    res_u = _support_hough_center(pts_u[:, :2] @ u_hat, pts_u[:, 2], faces_u,
                                  c_u_prior, cam_u, params)
    res_v = _support_hough_center(pts_v[:, :2] @ v_hat, pts_v[:, 2], faces_v,
                                  c_v_prior, cam_v, params)
    if res_u is None or res_v is None:
        return None
    cand_u, votes_u = res_u
    cand_v, votes_v = res_v
    coarse = _surface_coarse_mid(cropped, u_hat, v_hat, prior.size_z)
    pick_u = _pick_support_candidate(cand_u, None if coarse is None else coarse[0])
    pick_v = _pick_support_candidate(cand_v, None if coarse is None else coarse[1])
    if pick_u is None or pick_v is None:
        return None
    center = pick_u[0] * u_hat + pick_v[0] * v_hat
    return center, yaw, {
        "n_support": int(support_pts.shape[0]),
        "n_u": int(pts_u.shape[0]),
        "n_v": int(pts_v.shape[0]),
        "sharp": sharp,
        "margin": margin,
        "faces_u": pick_u[1],
        "faces_v": pick_v[1],
        "n_cand_u": len(cand_u),
        "n_cand_v": len(cand_v),
        "votes_u": votes_u,
        "votes_v": votes_v,
    }


def fit_target(
    pts_xyz: np.ndarray,
    prior: TargetPriorSpec,
    params: Optional[FitParams] = None,
    sensor_xy: Optional[Tuple[float, float]] = None,
    support: Optional[SupportPriorSpec] = None,
) -> FitResult:
    """在先验附近裁剪高度带并拟合竖放或平放目标，返回 :class:`FitResult`。

    ``support`` 非 None 且目标为平放时走**支撑竖直面反推中心**路径（方案 A）；
    该路径检不出竖直面时返回 ``ok=False``，不退化到表面拟合。
    """
    params = params or FitParams()
    if prior.size_x <= 0.0 or prior.size_y <= 0.0:
        return _fail("先验尺寸 size_x/size_y 必须为正")
    if prior.z_max <= prior.z_min:
        return _fail("先验高度带 z_max 必须大于 z_min")

    use_support = (
        support is not None
        and bool(params.support_path_enable)
        and int(prior.target_type) == TYPE_FLAT
    )
    roi_extra = float(params.support_roi_extra_m) if use_support else 0.0
    roi_radius = 0.75 * max(prior.size_x, prior.size_y) + params.roi_margin_m + roi_extra
    cropped = crop_height_and_roi(
        pts_xyz,
        z_min=prior.z_min,
        z_max=prior.z_max,
        center_xy=(prior.rough_x, prior.rough_y),
        roi_radius=roi_radius,
    )
    if cropped.shape[0] < params.min_inliers:
        return _fail(
            "高度带与 ROI 裁剪后点数不足: %d < %d" % (cropped.shape[0], params.min_inliers),
            int(cropped.shape[0]),
        )

    if use_support:
        res = fit_support_center(cropped, prior, support, params, sensor_xy)
        if res is None:
            return _fail(
                "声明支撑但本帧未检出可用支撑竖直面（不退化到表面拟合）",
                int(cropped.shape[0]),
            )
        center, yaw, info = res
        return FitResult(
            ok=True,
            x=float(center[0]),
            y=float(center[1]),
            yaw=float(yaw),
            confidence=float(params.support_confidence),
            span_x=float(prior.size_x),
            span_y=float(prior.size_y),
            n_inliers=int(info["n_support"]),
            var_xy=float(params.base_sigma_xy_m ** 2),
            var_yaw=float(params.base_sigma_yaw_rad ** 2),
            partial=False,
            reason="ok_support",
        )

    raw_xy = cropped[:, :2]
    clean_xy = denoise_xy(
        raw_xy,
        cell_size=params.denoise_cell_m,
        min_neighbors=params.denoise_min_pts,
    )

    if int(prior.target_type) == TYPE_VERTICAL:
        return _fit_vertical(clean_xy, raw_xy, prior, params, sensor_xy)
    if int(prior.target_type) == TYPE_FLAT:
        layered = _flat_surface_layer(cropped, prior, params)
        if layered.shape[0] != cropped.shape[0]:
            raw_xy = layered[:, :2]
            clean_xy = denoise_xy(
                raw_xy,
                cell_size=params.denoise_cell_m,
                min_neighbors=params.denoise_min_pts,
            )
        return _fit_flat(clean_xy, raw_xy, prior, params, sensor_xy)
    return _fail(f"未知目标类型: {prior.target_type}")
