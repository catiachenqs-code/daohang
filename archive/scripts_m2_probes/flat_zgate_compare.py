#!/usr/bin/env python3
"""派工单 #8 第 2 项：目标表面层高度门的几种定义对比（修正真值口径）。

平放目标的自身表面是水平薄层，支撑结构（角墩/台车腿）必在其下方且呈竖直面。
因此可以用"先验 size_z 附近的薄 z 层"把目标表面点与支撑点分开。
本脚本比较几种门定义下：
  - 剩余点数、是否饿死
  - 每轴边界到真实网片边缘 (±0.2884) 的缺口
  - 分位中点 / 近侧锚定 / 远侧锚定 / 强边锚定 的中心误差
用法：python3 scripts/flat_zgate_compare.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

import lock_quality_gate_replay as L  # noqa: E402
from ranger_mini_v3_targetperception.fitting import FitParams  # noqa: E402
from ranger_mini_v3_targetperception.cloud_ops import crop_height_and_roi  # noqa: E402
from flat_fix_prototype import surface_layer_mask  # noqa: E402

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
TRUTH = np.array([4.00, 1.85])
HALF = 0.2884
L_PRIOR = 0.58


def gate(cropped, prior_z, kind):
    z = cropped[:, 2]
    if kind == "none":
        return np.ones(z.size, dtype=bool)
    if kind == "slab_wide":
        return (z >= prior_z - 0.005) & (z <= prior_z + 0.030)
    if kind == "slab_tight":
        return (z >= prior_z - 0.002) & (z <= prior_z + 0.025)
    if kind == "slab_mid":
        return (z >= prior_z - 0.003) & (z <= prior_z + 0.027)
    if kind == "cluster":
        m = surface_layer_mask(z, prior_z)
        return m if m is not None else np.zeros(z.size, dtype=bool)
    raise ValueError(kind)


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    for kind in ("none", "slab_wide", "slab_mid", "slab_tight", "cluster"):
        rows = []
        for f in frames:
            prior = f["prior"]
            cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                          center_xy=(prior.rough_x, prior.rough_y),
                                          roi_radius=roi)
            if cropped.shape[0] < 15:
                continue
            m = gate(cropped, prior.size_z, kind)
            pts = cropped[m]
            if pts.shape[0] < 12:
                continue
            rel = pts[:, :2] - TRUTH
            u, v = rel[:, 0], rel[:, 1]
            cam = np.array(f["sensor"]) - TRUTH
            out = {}
            for axis, a, cam_coord in (("u", u, cam[0]), ("v", v, cam[1])):
                lo, hi = float(np.percentile(a, 1)), float(np.percentile(a, 99))
                n_lo = int(np.sum(np.abs(a - lo) <= 0.02))
                n_hi = int(np.sum(np.abs(a - hi) <= 0.02))
                near_is_lo = cam_coord < 0.5 * (lo + hi)
                mid = 0.5 * (lo + hi)
                near = lo + 0.5 * L_PRIOR if near_is_lo else hi - 0.5 * L_PRIOR
                far = hi - 0.5 * L_PRIOR if near_is_lo else lo + 0.5 * L_PRIOR
                strong = lo + 0.5 * L_PRIOR if n_lo >= n_hi else hi - 0.5 * L_PRIOR
                out[axis] = (lo, hi, n_lo, n_hi, mid, near, far, strong,
                             lo + HALF, hi - HALF)
            e_mid = math.hypot(out["u"][4], out["v"][4])
            e_near = math.hypot(out["u"][5], out["v"][5])
            e_far = math.hypot(out["u"][6], out["v"][6])
            e_strong = math.hypot(out["u"][7], out["v"][7])
            rows.append((f["idx"], pts.shape[0], e_mid, e_near, e_far, e_strong,
                         out["u"][8], out["u"][9], out["v"][8], out["v"][9]))

        if not rows:
            print("%-12s 无可用帧" % kind)
            continue
        a = np.array([[r[2], r[3], r[4], r[5]] for r in rows])
        gaps_u = np.array([[r[6], r[7]] for r in rows])
        gaps_v = np.array([[r[8], r[9]] for r in rows])
        print("=== %-12s 帧数=%3d  平均点数=%.0f" % (kind, len(rows), np.mean([r[1] for r in rows])))
        print("    误差 mean/max/≤0.05 帧数:  中点 %.3f/%.3f/%d | 近锚 %.3f/%.3f/%d | 远锚 %.3f/%.3f/%d | 强边 %.3f/%.3f/%d"
              % (a[:, 0].mean(), a[:, 0].max(), int((a[:, 0] <= 0.05).sum()),
                 a[:, 1].mean(), a[:, 1].max(), int((a[:, 1] <= 0.05).sum()),
                 a[:, 2].mean(), a[:, 2].max(), int((a[:, 2] <= 0.05).sum()),
                 a[:, 3].mean(), a[:, 3].max(), int((a[:, 3] <= 0.05).sum())))
        print("    u 缺口(lo,hi) 均值: %+.3f / %+.3f | v 缺口 均值: %+.3f / %+.3f"
              % (gaps_u[:, 0].mean(), gaps_u[:, 1].mean(),
                 gaps_v[:, 0].mean(), gaps_v[:, 1].mean()))
        good = [r for r in rows if r[2] <= 0.05]
        print("    中点≤0.05 的帧: %s" % " ".join(str(r[0]) for r in good[:30]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
