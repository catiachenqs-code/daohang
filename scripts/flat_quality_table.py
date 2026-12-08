#!/usr/bin/env python3
"""派工单 #8 第 2 项：逐帧质量指标与误差对照（slab 高度门 + 分位中点，修正真值）。

目的：找出能把"误差≤0.05 的帧"与坏帧分开的通用质量判据
（点数、跨度比、两侧边缘支撑点数、边界到先验尺寸的余量等）。
用法：python3 scripts/flat_quality_table.py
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

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
TRUTH = np.array([4.00, 1.85])
HALF = 0.2884
L_PRIOR = 0.58


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m
    print("idx | n_all n_surf | span_u span_v | u缺口(lo,hi) v缺口(lo,hi) | 边缘支撑 u(lo,hi) v(lo,hi)"
          " | err_mid | cam_d | 判定")
    rows = []
    for f in frames:
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        if cropped.shape[0] < 15:
            continue
        z = cropped[:, 2]
        m = (z >= prior.size_z - 0.005) & (z <= prior.size_z + 0.030)
        pts = cropped[m]
        if pts.shape[0] < 12:
            continue
        rel = pts[:, :2] - TRUTH
        u, v = rel[:, 0], rel[:, 1]

        def axis(a):
            lo, hi = float(np.percentile(a, 1)), float(np.percentile(a, 99))
            n_lo = int(np.sum(np.abs(a - lo) <= 0.02))
            n_hi = int(np.sum(np.abs(a - hi) <= 0.02))
            return lo, hi, n_lo, n_hi

        ul, uh, unl, unh = axis(u)
        vl, vh, vnl, vnh = axis(v)
        err = math.hypot(0.5 * (ul + uh), 0.5 * (vl + vh))
        cam_d = math.hypot(f["sensor"][0] - TRUTH[0], f["sensor"][1] - TRUTH[1])
        span_u, span_v = uh - ul, vh - vl
        good = err <= 0.05
        rows.append((f["idx"], pts.shape[0], span_u, span_v, err, good, cam_d,
                     unl, unh, vnl, vnh, ul + HALF, uh - HALF, vl + HALF, vh - HALF))
        print("%3d | %4d %4d | %.3f %.3f | %+.3f %+.3f  %+.3f %+.3f | %2d %2d  %2d %2d | %.3f | %.2f | %s"
              % (f["idx"], cropped.shape[0], pts.shape[0], span_u, span_v,
                 ul + HALF, uh - HALF, vl + HALF, vh - HALF,
                 unl, unh, vnl, vnh, err, cam_d, "GOOD" if good else ""))

    if rows:
        print("--- 判据筛选效果（GOOD=误差≤0.05）")
        for name, fn in (
            ("n_surf>=30", lambda r: r[1] >= 30),
            ("n_surf>=40", lambda r: r[1] >= 40),
            ("span_u>=0.50 & span_v>=0.50", lambda r: r[2] >= 0.50 and r[3] >= 0.50),
            ("span_u>=0.55 & span_v>=0.55", lambda r: r[2] >= 0.55 and r[3] >= 0.55),
            ("span_v>=0.45", lambda r: r[3] >= 0.45),
            ("支撑 u>=3&3 v>=3&3", lambda r: r[7] >= 3 and r[8] >= 3 and r[9] >= 3 and r[10] >= 3),
            ("n>=30 & span_v>=0.45", lambda r: r[1] >= 30 and r[3] >= 0.45),
            ("n>=30 & span_u>=0.5 & span_v>=0.45", lambda r: r[1] >= 30 and r[2] >= 0.50 and r[3] >= 0.45),
        ):
            sel = [r for r in rows if fn(r)]
            if not sel:
                print("    %-34s 选中 0 帧" % name)
                continue
            e = np.array([r[4] for r in sel])
            print("    %-34s 选中 %3d 帧 | 误差 mean=%.3f max=%.3f | GOOD %d/%d"
                  % (name, len(sel), e.mean(), e.max(),
                     int(sum(1 for r in sel if r[5])), len(sel)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
