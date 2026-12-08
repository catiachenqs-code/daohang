#!/usr/bin/env python3
"""派工单 #8 第 1 项（细化）：摊开单个完整帧的带内点，按高度与 (u,v) 分布定位偏差来源。

用法：python3 scripts/flat_frame_dump.py [idx ...]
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
HALF = 0.2875
BAR_PITCH = 0.115


def main():
    want = [int(a) for a in sys.argv[1:] if a.isdigit()]
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m
    for f in frames:
        if want and f["idx"] not in want:
            continue
        r, err, _ = L.eval_frame(f, params)
        if not r.ok or r.partial:
            continue
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        raw = cropped[:, :2]
        clean = denoise_xy(raw, params.denoise_cell_m, params.denoise_min_pts)
        # denoise 返回原始点子集：按坐标精确回溯 z
        key = {}
        for i, p in enumerate(raw):
            key[(round(p[0], 6), round(p[1], 6))] = cropped[i, 2]
        z = np.array([key[(round(p[0], 6), round(p[1], 6))] for p in clean])

        yaw = r.yaw
        u_hat = np.array([math.cos(yaw), math.sin(yaw)])
        v_hat = np.array([-math.sin(yaw), math.cos(yaw)])
        truth = np.array(f["truth"][:2])
        rel = clean - truth
        u = rel @ u_hat
        v = rel @ v_hat
        cam = np.array(f["sensor"]) - truth
        print("=== idx=%d err=%.3f yaw=%.3f span=(%.3f,%.3f) 相机相对真值(世界向)=(%.2f,%.2f) 距=%.2f" % (
            f["idx"], err, yaw, r.span_x, r.span_y, cam[0], cam[1], f["cam_d"]))
        print("    相机在 u=%.2f v=%.2f（u/v 为拟合朝向）" % (float(cam @ u_hat), float(cam @ v_hat)))
        hz, edges = np.histogram(z, bins=np.arange(0.44, 0.62, 0.01))
        print("    z 直方(0.01 m/格, 0.44→0.61):", hz.tolist())
        order = np.argsort(v)
        print("    v     u     z     | 距最近网片筋线(±0.2875,±0.1725,±0.0575)")
        for i in order:
            near_v = min(abs(abs(v[i]) - b) for b in (0.2875, 0.1725, 0.0575))
            near_u = min(abs(abs(u[i]) - b) for b in (0.2875, 0.1725, 0.0575))
            print("   %+.3f %+.3f %.3f | dv_bar=%.3f du_bar=%.3f" % (
                v[i], u[i], z[i], near_v, near_u))
    return 0


if __name__ == "__main__":
    sys.exit(main())
