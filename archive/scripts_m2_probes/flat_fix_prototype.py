#!/usr/bin/env python3
"""派工单 #8 第 2 项原型：验证两种通用化修复在 103 帧上的效果（不改源码）。

变体：
  V0 baseline                现行算法（高度带 + 分位中点）
  V1 zgate                   只加"目标自身表面层"高度门（剔除角墩竖直侧面）
  V2 zgate+anchor            高度门 + 先验尺寸单边锚定（缺失侧不再参与中点）
  V3 anchor                  只做单边锚定

高度门原理（通用，不写死任何坐标）：
  平放目标的自身表面是水平面，支撑结构（角墩/台车腿）一定在它下方。
  在先验高度带内按 5 mm 分箱聚类，选"最接近先验 size_z"的簇（无 size_z 时取最高簇），
  只保留该簇的点；点数不足时回退到全带（不饿死）。

单边锚定原理（通用）：
  矩形目标尺寸由先验给出。若某一轴观测跨度明显小于先验尺寸，说明有一侧边缘
  没被看到（被支撑块遮挡或掠射角下丢失），此时"分位中点"会把中心往看得见的一侧拉。
  改为比较两侧边缘的支撑强度（边缘 ±2 cm 内点数），锚定在更强的一侧，
  用先验半长补出中心。

用法：python3 scripts/flat_fix_prototype.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

import lock_quality_gate_replay as L  # noqa: E402
from ranger_mini_v3_targetperception import fitting as F  # noqa: E402
from ranger_mini_v3_targetperception.fitting import FitParams, FitResult  # noqa: E402
from ranger_mini_v3_targetperception.cloud_ops import crop_height_and_roi, denoise_xy  # noqa: E402
from ranger_mini_v3_targetperception.tracker import OdomTargetTracker, TrackerParams  # noqa: E402
from ranger_mini_v3_targetperception.se2 import angle_diff, wrap_angle  # noqa: E402

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60


# ---------------------------------------------------------------- 高度门
def surface_layer_mask(z, prior_z, bin_m=0.005, min_share=0.06, min_pts=8):
    """返回目标自身表面层的布尔掩码；无法判定时返回 None（调用方回退全带）。"""
    n = int(z.size)
    if n < max(min_pts, 3):
        return None
    zlo, zhi = float(z.min()), float(z.max())
    if zhi - zlo < bin_m:
        return None
    nb = int(math.ceil((zhi - zlo) / bin_m)) + 1
    idx = np.floor((z - zlo) / bin_m).astype(int)
    counts = np.bincount(idx, minlength=nb)

    clusters = []
    i = 0
    while i < nb:
        if counts[i] == 0:
            i += 1
            continue
        start = end = i
        gap = 0
        j = i + 1
        while j < nb:
            if counts[j] > 0:
                end, gap = j, 0
            else:
                gap += 1
                if gap > 1:
                    break
            j += 1
        clusters.append((start, end, int(counts[start:end + 1].sum())))
        i = end + 1

    min_count = max(min_pts, min_share * n)
    cands = [c for c in clusters if c[2] >= min_count]
    if not cands:
        return None
    if prior_z is not None and prior_z > 0.0:
        best = min(cands, key=lambda c: abs(zlo + 0.5 * (c[0] + c[1] + 1) * bin_m - prior_z))
    else:
        best = max(cands, key=lambda c: c[1])
    lo = zlo + best[0] * bin_m
    hi = zlo + (best[1] + 1) * bin_m
    return (z >= lo - 1e-9) & (z <= hi + 1e-9)


# ---------------------------------------------------------------- 单边锚定
def anchored_center(lo, hi, prior_len, proj, band=0.02, both_ratio=0.96):
    span = hi - lo
    if span >= prior_len * both_ratio:
        return 0.5 * (lo + hi), "mid"
    n_lo = int(np.sum(np.abs(proj - lo) <= band))
    n_hi = int(np.sum(np.abs(proj - hi) <= band))
    if n_lo > n_hi:
        return lo + 0.5 * prior_len, "anchor_lo"
    if n_hi > n_lo:
        return hi - 0.5 * prior_len, "anchor_hi"
    return 0.5 * (lo + hi), "mid_tie"


# ---------------------------------------------------------------- 平放拟合（带开关）
def fit_flat_variant(pts_xy, prior, params, sensor_xy, anchor):
    """与 F._fit_flat 同流程，仅在中心估计处按 anchor 开关替换。"""
    n_pts = pts_xy.shape[0]
    if n_pts < params.min_inliers:
        return F._fail("平放目标裁剪后点数不足: %d < %d" % (n_pts, params.min_inliers), n_pts)

    mean_xy = np.mean(pts_xy, axis=0)
    centered = pts_xy - mean_xy

    coarse_angles = np.linspace(-0.25 * math.pi, 0.25 * math.pi, 360, endpoint=False)
    coarse_scores = F._rectangle_score(centered, coarse_angles, params.edge_band_m)
    top_idx = np.argsort(coarse_scores)[:3]
    fine_chunks = []
    for idx in top_idx:
        a0 = float(coarse_angles[idx])
        fine_chunks.append(np.linspace(a0 - math.radians(1.0), a0 + math.radians(1.0), 101))
    fine_angles = np.concatenate(fine_chunks)
    fine_scores = F._rectangle_score(centered, fine_angles, params.edge_band_m)
    theta_opt = float(fine_angles[int(np.argmin(fine_scores))])

    candidates = [wrap_angle(theta_opt + k * 0.5 * math.pi) for k in range(4)]
    is_square = abs(prior.size_x - prior.size_y) <= 0.05

    def _bounds_for_yaw(yaw_val):
        uh = np.array([math.cos(yaw_val), math.sin(yaw_val)], dtype=float)
        vh = np.array([-math.sin(yaw_val), math.cos(yaw_val)], dtype=float)
        u_proj = centered @ uh
        v_proj = centered @ vh
        u_s = F._trim_1d_outliers(u_proj, params.max_segment_gap_m,
                                  float((np.array([prior.rough_x, prior.rough_y]) - mean_xy) @ uh))
        v_s = F._trim_1d_outliers(v_proj, params.max_segment_gap_m,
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
            aspect_match = (su >= sv) == prior_x_ge_y
            scored.append((0 if aspect_match else 1, abs(angle_diff(a, prior.rough_yaw)),
                           a, uh, vh, ul, uhi, vl, vhi, up, vp))
        scored.sort(key=lambda item: (item[0], item[1]))
        _, _, yaw, u_hat, v_hat, u_lo, u_hi, v_lo, v_hi, u_proj, v_proj = scored[0]

    span_u = max(0.0, u_hi - u_lo)
    span_v = max(0.0, v_hi - v_lo)

    tol_ratio = params.flat_size_tol_ratio
    max_u = prior.size_x * (1.0 + tol_ratio)
    max_v = prior.size_y * (1.0 + tol_ratio)
    if span_u > max_u or span_v > max_v:
        return F._fail("平放目标尺寸超限（疑似混入角墩/支撑块）: (%.3f, %.3f) > (%.3f, %.3f)"
                       % (span_u, span_v, max_u, max_v), n_pts)
    min_u = prior.size_x * params.min_visible_ratio
    min_v = prior.size_y * params.min_visible_ratio
    if span_u < min_u or span_v < min_v:
        return F._fail("平放目标可见尺寸不足: (%.3f, %.3f) < (%.3f, %.3f)"
                       % (span_u, span_v, min_u, min_v), n_pts)

    full_u = span_u >= prior.size_x * params.partial_span_ratio
    full_v = span_v >= prior.size_y * params.partial_span_ratio
    if not full_u and not full_v:
        return F._fail("平放目标两轴同时残缺过多: (%.3f, %.3f)" % (span_u, span_v), n_pts)

    prior_rel = np.array([prior.rough_x, prior.rough_y], dtype=float) - mean_xy
    u_prior = float(prior_rel @ u_hat)
    v_prior = float(prior_rel @ v_hat)
    su_coord = sv_coord = None
    if sensor_xy is not None:
        s_rel = np.array(sensor_xy, dtype=float) - mean_xy
        su_coord = float(s_rel @ u_hat)
        sv_coord = float(s_rel @ v_hat)

    if full_u:
        if anchor:
            u_c, _ = anchored_center(u_lo, u_hi, prior.size_x, u_proj)
        else:
            u_c = 0.5 * (u_lo + u_hi)
    else:
        u_c = F._disambiguate_half_center(u_lo, u_hi, prior.size_x, u_prior,
                                          sensor_coord=su_coord, fg_coords=None)
    if full_v:
        if anchor:
            v_c, _ = anchored_center(v_lo, v_hi, prior.size_y, v_proj)
        else:
            v_c = 0.5 * (v_lo + v_hi)
    else:
        v_c = F._disambiguate_half_center(v_lo, v_hi, prior.size_y, v_prior,
                                          sensor_coord=sv_coord, fg_coords=None)

    center_xy = mean_xy + u_c * u_hat + v_c * v_hat
    partial = not (full_u and full_v)
    in_box = ((u_proj >= u_lo - 0.03) & (u_proj <= u_hi + 0.03)
              & (v_proj >= v_lo - 0.03) & (v_proj <= v_hi + 0.03))
    n_inliers = int(np.sum(in_box))
    vis_ratio = min(1.0, 0.5 * (span_u / max(1e-6, prior.size_x)
                                + span_v / max(1e-6, prior.size_y)))
    conf = float(np.clip(0.35 + 0.65 * vis_ratio, 0.1, 1.0))
    scale = 1.5 if partial else 1.0
    var_xy = (params.base_sigma_xy_m * scale / max(0.5, vis_ratio)) ** 2
    var_yaw = (params.base_sigma_yaw_rad * scale / max(0.5, vis_ratio)) ** 2
    return FitResult(ok=True, x=float(center_xy[0]), y=float(center_xy[1]), yaw=float(yaw),
                     confidence=conf, span_x=span_u, span_y=span_v, n_inliers=n_inliers,
                     var_xy=float(var_xy), var_yaw=float(var_yaw), partial=partial,
                     reason="ok" if not partial else "ok_partial")


def fit_variant(pts_xyz, prior, params, sensor_xy, zgate, anchor):
    roi_radius = 0.75 * max(prior.size_x, prior.size_y) + params.roi_margin_m
    cropped = crop_height_and_roi(pts_xyz, z_min=prior.z_min, z_max=prior.z_max,
                                  center_xy=(prior.rough_x, prior.rough_y),
                                  roi_radius=roi_radius)
    if cropped.shape[0] < params.min_inliers:
        return F._fail("高度带与 ROI 裁剪后点数不足: %d" % cropped.shape[0], int(cropped.shape[0]))
    if zgate:
        mask = surface_layer_mask(cropped[:, 2], prior.size_z)
        if mask is not None and int(mask.sum()) >= params.min_inliers:
            cropped = cropped[mask]
    clean_xy = denoise_xy(cropped[:, :2], cell_size=params.denoise_cell_m,
                          min_neighbors=params.denoise_min_pts)
    return fit_flat_variant(clean_xy, prior, params, sensor_xy, anchor)


# ---------------------------------------------------------------- 评测
def evaluate(frames, zgate, anchor, label):
    params = FitParams()
    rows = []
    tracker = OdomTargetTracker(TrackerParams())
    lock_idx = None
    lock_err = None
    final_err = None
    for f in frames:
        r = fit_variant(f["pts"], f["prior"], params, f["sensor"], zgate, anchor)
        truth = f["truth"]
        err = math.hypot(r.x - truth[0], r.y - truth[1]) if r.ok else None
        rows.append((f["idx"], r.ok, r.partial, err, r.span_x, r.span_y, r.reason))
        was_locked = tracker.locked
        tracker.update_perception(float(f["idx"]), r)
        if tracker.locked and lock_idx is None:
            lock_idx = f["idx"]
            t = tracker.target_in_odom
            lock_err = math.hypot(t[0] - truth[0], t[1] - truth[1])
        if tracker.locked:
            t = tracker.target_in_odom
            final_err = math.hypot(t[0] - truth[0], t[1] - truth[1])
    ok = [r for r in rows if r[1]]
    full = [r for r in ok if not r[2]]
    part = [r for r in ok if r[2]]
    e_full = np.array([r[3] for r in full]) if full else np.array([np.nan])
    e_part = np.array([r[3] for r in part]) if part else np.array([np.nan])
    print("=== %s" % label)
    print("    ok=%d (完整=%d, partial=%d) | 完整帧 err mean=%.3f max=%.3f | partial err mean=%.3f max=%.3f"
          % (len(ok), len(full), len(part), np.nanmean(e_full), np.nanmax(e_full),
             np.nanmean(e_part), np.nanmax(e_part)))
    print("    tracker: lock_idx=%s lock_err=%s final_err=%s"
          % (lock_idx, "%.3f" % lock_err if lock_err is not None else "未锁定",
             "%.3f" % final_err if final_err is not None else "-"))
    print("    完整帧明细: " + " ".join("%d:%.3f" % (r[0], r[3]) for r in full))
    return rows


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    print("frames=%d" % len(frames))
    for label, zg, an in (("V0 baseline", False, False),
                          ("V1 zgate", True, False),
                          ("V2 zgate+anchor", True, True),
                          ("V3 anchor", False, True)):
        evaluate(frames, zg, an, label)
    return 0


if __name__ == "__main__":
    sys.exit(main())
