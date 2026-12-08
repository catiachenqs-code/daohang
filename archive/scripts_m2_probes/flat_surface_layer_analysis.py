#!/usr/bin/env python3
"""派工单 #8 第 1/2 项：目标表面层（薄 z 层）几何可达性分析。

对 103 帧逐帧：
  1. 用"最接近先验 size_z 的 z 簇"选出目标自身表面层点（剔除角墩竖直侧面）；
  2. 在真值朝向 (u, v) 下给出该层点的边界、两侧边缘支撑点数、
     边界到真实网片边缘 (±0.2875) 的缺口；
  3. 评估三种中心估计：分位中点 / 强边锚定(先验半长) / 弱边锚定。
目的：确认"缺失的是哪一侧、能否用先验尺寸单边锚定把误差压进 0.05 m"。
用法：python3 scripts/flat_surface_layer_analysis.py [--all]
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
HALF = 0.2875
L_PRIOR = 0.58


def edge_support(proj, bound, band=0.02):
    return int(np.sum(np.abs(proj - bound) <= band))


def main():
    show_all = "--all" in sys.argv
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    print("idx | n_band n_surf | u_lo   u_hi  (缺口lo/hi) sup_lo sup_hi | v_lo   v_hi  (缺口lo/hi) sup_lo sup_hi"
          " | err_mid err_anchorStrong err_anchorWeak | cam(u,v)")
    stats = []
    for f in frames:
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        if cropped.shape[0] < 15:
            continue
        mask = surface_layer_mask(cropped[:, 2], prior.size_z)
        if mask is None:
            continue
        surf = cropped[mask]
        if surf.shape[0] < 8:
            continue
        tyaw = f["truth"][2]
        u_hat = np.array([math.cos(tyaw), math.sin(tyaw)])
        v_hat = np.array([-math.sin(tyaw), math.cos(tyaw)])
        rel = surf[:, :2] - np.array(f["truth"][:2])
        u = rel @ u_hat
        v = rel @ v_hat
        cam = np.array(f["sensor"]) - np.array(f["truth"][:2])
        cu, cv = float(cam @ u_hat), float(cam @ v_hat)

        def axis_eval(a):
            lo, hi = float(np.percentile(a, 1)), float(np.percentile(a, 99))
            s_lo, s_hi = edge_support(a, lo), edge_support(a, hi)
            mid = 0.5 * (lo + hi)
            strong = lo + 0.5 * L_PRIOR if s_lo >= s_hi else hi - 0.5 * L_PRIOR
            weak = hi - 0.5 * L_PRIOR if s_lo >= s_hi else lo + 0.5 * L_PRIOR
            return lo, hi, s_lo, s_hi, mid, strong, weak

        ul, uh, usl, ush, umid, ustr, uweak = axis_eval(u)
        vl, vh, vsl, vsh, vmid, vstr, vweak = axis_eval(v)
        e_mid = math.hypot(umid, vmid)
        e_str = math.hypot(ustr, vstr)
        e_weak = math.hypot(uweak, vweak)
        stats.append((f["idx"], int(cropped.shape[0]), int(surf.shape[0]), e_mid, e_str, e_weak))

        if show_all or True:
            print("%3d | %5d %5d | %+.3f %+.3f (%+.3f/%+.3f) %4d %4d | %+.3f %+.3f (%+.3f/%+.3f) %4d %4d"
                  " | %.3f %.3f %.3f | (%+.2f,%+.2f)" % (
                      f["idx"], cropped.shape[0], surf.shape[0],
                      ul, uh, ul + HALF, uh - HALF, usl, ush,
                      vl, vh, vl + HALF, vh - HALF, vsl, vsh,
                      e_mid, e_str, e_weak, cu, cv))

    if stats:
        arr = np.array([[s[3], s[4], s[5]] for s in stats])
        print("--- 汇总（%d 帧有表面层）" % len(stats))
        print("    分位中点      mean=%.3f max=%.3f  ≤0.05 帧数=%d" % (
            arr[:, 0].mean(), arr[:, 0].max(), int((arr[:, 0] <= 0.05).sum())))
        print("    强边锚定      mean=%.3f max=%.3f  ≤0.05 帧数=%d" % (
            arr[:, 1].mean(), arr[:, 1].max(), int((arr[:, 1] <= 0.05).sum())))
        print("    弱边锚定      mean=%.3f max=%.3f  ≤0.05 帧数=%d" % (
            arr[:, 2].mean(), arr[:, 2].max(), int((arr[:, 2] <= 0.05).sum())))
    return 0


if __name__ == "__main__":
    sys.exit(main())
