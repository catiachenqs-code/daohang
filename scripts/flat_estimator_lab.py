#!/usr/bin/env python3
"""派工单 #8 第 2 项：平放中心估计器实验台（修正真值口径，不改源码）。

真值口径：点云所在坐标系里网片恒在 (4.00,1.85,0)（由静止帧角墩反推验证，
见 scripts/flat_block_derived_center.py）。

对每帧：
  1. 高度带裁剪（先验 z_min/z_max）；
  2. 可选"目标表面层"门：按 5 mm 分箱聚类，取最接近先验 size_z 的簇
     （平放目标自身表面是水平面，支撑结构必在其下方 —— 通用几何原理）；
  3. 可选去噪；
  4. 在点集上做最小周长+贴边度矩形朝向搜索（沿用现行评分）；
  5. 中心估计（可切换）：
       mid        现行分位中点
       near       锚定靠相机一侧边界 + 先验半长
       far        锚定远离相机一侧边界 - 先验半长
       strong     锚定边缘支撑点数更多的一侧
       auto       span≥0.96L 用 mid，否则用 strong
输出每种组合的误差统计与 tracker 锁定误差。
用法：python3 scripts/flat_estimator_lab.py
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
from flat_fix_prototype import surface_layer_mask  # noqa: E402

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
TRUTH = (4.00, 1.85, 0.0)


def edge_support(proj, bound, band=0.02):
    return int(np.sum(np.abs(proj - bound) <= band))


def estimate(pts_xy, prior, params, sensor_xy, mode):
    """返回 (center_xy, yaw, span_u, span_v, full_u, full_v, note)。"""
    n_pts = pts_xy.shape[0]
    if n_pts < 8:
        return None
    mean_xy = np.mean(pts_xy, axis=0)
    centered = pts_xy - mean_xy
    coarse = np.linspace(-0.25 * math.pi, 0.25 * math.pi, 360, endpoint=False)
    cs = F._rectangle_score(centered, coarse, params.edge_band_m)
    top = np.argsort(cs)[:3]
    fine = np.concatenate([np.linspace(float(coarse[i]) - math.radians(1.0),
                                       float(coarse[i]) + math.radians(1.0), 101) for i in top])
    fs = F._rectangle_score(centered, fine, params.edge_band_m)
    theta = float(fine[int(np.argmin(fs))])
    cands = [wrap_angle(theta + k * 0.5 * math.pi) for k in range(4)]
    yaw = min(cands, key=lambda a: abs(angle_diff(a, prior.rough_yaw)))

    uh = np.array([math.cos(yaw), math.sin(yaw)])
    vh = np.array([-math.sin(yaw), math.cos(yaw)])
    up = centered @ uh
    vp = centered @ vh
    us = F._trim_1d_outliers(up, params.max_segment_gap_m,
                             float((np.array([prior.rough_x, prior.rough_y]) - mean_xy) @ uh))
    vs = F._trim_1d_outliers(vp, params.max_segment_gap_m,
                             float((np.array([prior.rough_x, prior.rough_y]) - mean_xy) @ vh))
    if us.size < 5 or vs.size < 5:
        return None
    u_lo, u_hi = float(np.percentile(us, 1)), float(np.percentile(us, 99))
    v_lo, v_hi = float(np.percentile(vs, 1)), float(np.percentile(vs, 99))
    span_u, span_v = max(0.0, u_hi - u_lo), max(0.0, v_hi - v_lo)

    def pick(lo, hi, Lp, proj, sensor_coord):
        if mode == "mid":
            return 0.5 * (lo + hi)
        s_lo, s_hi = edge_support(proj, lo), edge_support(proj, hi)
        if mode == "near":
            return lo + 0.5 * Lp if sensor_coord < 0.5 * (lo + hi) else hi - 0.5 * Lp
        if mode == "far":
            return hi - 0.5 * Lp if sensor_coord < 0.5 * (lo + hi) else lo + 0.5 * Lp
        if mode == "strong":
            return lo + 0.5 * Lp if s_lo >= s_hi else hi - 0.5 * Lp
        if mode == "auto":
            if (hi - lo) >= 0.96 * Lp:
                return 0.5 * (lo + hi)
            return lo + 0.5 * Lp if s_lo >= s_hi else hi - 0.5 * Lp
        raise ValueError(mode)

    su = sv = 0.0
    if sensor_xy is not None:
        s_rel = np.array(sensor_xy, dtype=float) - mean_xy
        su, sv = float(s_rel @ uh), float(s_rel @ vh)

    u_c = pick(u_lo, u_hi, prior.size_x, up, su)
    v_c = pick(v_lo, v_hi, prior.size_y, vp, sv)
    center = mean_xy + u_c * uh + v_c * vh
    full_u = span_u >= prior.size_x * params.partial_span_ratio
    full_v = span_v >= prior.size_y * params.partial_span_ratio
    return center, yaw, span_u, span_v, full_u, full_v


def run(frames, zgate, denoise, mode, min_pts=8, verbose=False):
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m
    tracker = OdomTargetTracker(TrackerParams())
    errs, notes = [], []
    lock = None
    final = None
    n_ok = 0
    for f in frames:
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        ok = False
        res = None
        if cropped.shape[0] >= min_pts:
            pts = cropped
            if zgate:
                m = surface_layer_mask(cropped[:, 2], prior.size_z)
                if m is not None and int(m.sum()) >= min_pts:
                    pts = cropped[m]
                else:
                    pts = None
            if pts is not None:
                xy = pts[:, :2]
                if denoise:
                    xy = denoise_xy(xy, params.denoise_cell_m, params.denoise_min_pts)
                res = estimate(xy, prior, params, f["sensor"], mode)
        if res is not None:
            center, yaw, su, sv, fu, fv = res
            err = math.hypot(center[0] - TRUTH[0], center[1] - TRUTH[1])
            partial = not (fu and fv)
            if su >= prior.size_x * params.min_visible_ratio and sv >= prior.size_y * params.min_visible_ratio:
                ok = True
                n_ok += 1
                errs.append((f["idx"], err, partial, su, sv))
                fit = FitResult(ok=True, x=float(center[0]), y=float(center[1]), yaw=float(yaw),
                                confidence=0.8, span_x=su, span_y=sv, n_inliers=10,
                                var_xy=params.base_sigma_xy_m ** 2,
                                var_yaw=params.base_sigma_yaw_rad ** 2,
                                partial=partial, reason="ok" if not partial else "ok_partial")
                tracker.update_perception(float(f["idx"]), fit)
                if tracker.locked and lock is None:
                    t = tracker.target_in_odom
                    lock = (f["idx"], math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1]),
                            tracker.lock_frame_info)
                if tracker.locked:
                    t = tracker.target_in_odom
                    final = math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1])
    if not errs:
        print("  %-28s 无可用帧" % ("zgate=%s denoise=%s %s" % (zgate, denoise, mode)))
        return
    e = np.array([x[1] for x in errs])
    full = [x for x in errs if not x[2]]
    ef = np.array([x[1] for x in full]) if full else np.array([np.nan])
    print("  %-28s ok=%3d 完整=%3d | 全部 mean=%.3f max=%.3f ≤0.05:%d | 完整帧 mean=%.3f max=%.3f"
          " | lock=%s final=%s" % (
              "zgate=%s dn=%s %s" % (zgate, denoise, mode), n_ok, len(full),
              e.mean(), e.max(), int((e <= 0.05).sum()),
              np.nanmean(ef), np.nanmax(ef),
              ("idx%d err=%.3f" % (lock[0], lock[1])) if lock else "未锁定",
              ("%.3f" % final) if final is not None else "-"))
    if verbose:
        print("      " + " ".join("%d:%.3f%s" % (x[0], x[1], "p" if x[2] else "") for x in errs))


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    for f in frames:
        f["truth"] = TRUTH
    print("frames=%d  真值口径=恒定 (4.00,1.85,0)" % len(frames))
    for zgate in (False, True):
        for dn in (True, False):
            for mode in ("mid", "near", "far", "strong", "auto"):
                run(frames, zgate, dn, mode)
    return 0


if __name__ == "__main__":
    sys.exit(main())
