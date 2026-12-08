#!/usr/bin/env python3
"""派工单 #8 第 1 项：用真值朝向（而非拟合 yaw）重新投影，核对角墩/网片筋线的实际位置。

期望几何（相对网片中心，世界轴）：
  网片筋线  ±0.0575, ±0.1725, ±0.2875
  角墩侧面  ±0.16（内侧面）, ±0.36（外侧面）
输出：每个观测点相对"最近期望面"的残差，直方统计残差分布，
并统计每个期望面上有多少点（判断哪一侧丢失）。
用法：python3 scripts/flat_truth_frame_dump.py [idx ...] [--all]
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
from ranger_mini_v3_targetperception.cloud_ops import crop_height_and_roi, denoise_xy  # noqa: E402

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
BARS = (0.0575, 0.1725, 0.2875)
FACES = (0.16, 0.36)


def main():
    want = [int(a) for a in sys.argv[1:] if a.isdigit()]
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    all_res = []
    for f in frames:
        r, err, _ = L.eval_frame(f, params)
        if not r.ok or r.partial:
            continue
        if want and f["idx"] not in want:
            continue
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        raw = cropped[:, :2]
        clean = denoise_xy(raw, params.denoise_cell_m, params.denoise_min_pts)
        key = {(round(p[0], 6), round(p[1], 6)): cropped[i, 2] for i, p in enumerate(raw)}
        z = np.array([key[(round(p[0], 6), round(p[1], 6))] for p in clean])

        tyaw = f["truth"][2]
        u_hat = np.array([math.cos(tyaw), math.sin(tyaw)])
        v_hat = np.array([-math.sin(tyaw), math.cos(tyaw)])
        rel = clean - np.array(f["truth"][:2])
        u = rel @ u_hat
        v = rel @ v_hat
        cam = np.array(f["sensor"]) - np.array(f["truth"][:2])
        cu, cv = float(cam @ u_hat), float(cam @ v_hat)

        print("=== idx=%d fit_err=%.3f fit_yaw=%.3f truth_yaw=%.3f 相机(u,v)=(%.2f,%.2f) n=%d" % (
            f["idx"], err, r.yaw, tyaw, cu, cv, u.size))
        print("    u: min=%+.3f p1=%+.3f p99=%+.3f max=%+.3f | v: min=%+.3f p1=%+.3f p99=%+.3f max=%+.3f" % (
            u.min(), np.percentile(u, 1), np.percentile(u, 99), u.max(),
            v.min(), np.percentile(v, 1), np.percentile(v, 99), v.max()))

        # 逐点归类：落在网片高度层（z>=0.515）还是角墩层
        mesh = z >= 0.515
        print("    z>=0.515(网片层) %d 点, z<0.515(角墩层) %d 点" % (int(mesh.sum()), int((~mesh).sum())))

        # 对每个期望面统计点数（|u| 或 |v| 落在该面 ±0.02 内）
        def count_on(axis_vals, targets, sign=None):
            out = []
            for t in targets:
                for sgn in (+1, -1):
                    if sign is not None and sgn != sign:
                        continue
                    m = np.abs(axis_vals - sgn * t) <= 0.02
                    out.append("%s%+.3f:%d" % ("u" if axis_vals is u else "v", sgn * t, int(m.sum())))
            return " ".join(out)

        print("    命中期望面(±0.02): " + count_on(u, FACES + BARS))
        print("                       " + count_on(v, FACES + BARS))

        # 残差直方：每个点到"最近期望面"的距离
        def nearest_resid(a):
            cands = [sgn * t for t in FACES + BARS for sgn in (+1, -1)]
            d = np.min(np.abs(a[:, None] - np.array(cands)[None, :]), axis=1)
            return d

        du = nearest_resid(u)
        dv = nearest_resid(v)
        print("    到最近期望面残差: u 中位=%.3f 90%%=%.3f | v 中位=%.3f 90%%=%.3f" % (
            np.median(du), np.percentile(du, 90), np.median(dv), np.percentile(dv, 90)))
        all_res.append((f["idx"], du, dv, u, v, z, cu, cv, err))

    if "--all" in sys.argv or not want:
        print("\n=== 汇总：各帧在 u/v 方向上 |坐标| 的极值与分位（判断哪一侧丢失）")
        print("idx | cam_u  cam_v | u_min  u_p1   u_p99  u_max | v_min  v_p1   v_p99  v_max | fit_err")
        for idx, du, dv, u, v, z, cu, cv, err in all_res:
            print("%3d | %+.2f %+.2f | %+.3f %+.3f %+.3f %+.3f | %+.3f %+.3f %+.3f %+.3f | %.3f" % (
                idx, cu, cv, u.min(), np.percentile(u, 1), np.percentile(u, 99), u.max(),
                v.min(), np.percentile(v, 1), np.percentile(v, 99), v.max(), err))
    return 0


if __name__ == "__main__":
    sys.exit(main())
