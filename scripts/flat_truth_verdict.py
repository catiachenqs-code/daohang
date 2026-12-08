#!/usr/bin/env python3
"""派工单 #8 第 1 项（判决）：用静止帧的角墩平面位置判定真值坐标系。

场景几何（世界文件 + OBJ 实测）：
  网片：中心 (4.00,1.85)，外表面 ±0.2884，筋线轴 ±0.0504/±0.1654/±0.2798，z 0.520~0.537
  角墩：中心 ±0.26，边长 0.2 → 竖直面 ±0.16（内）/±0.36（外），顶面 z=0.50
相机在 -u 侧（u≈-1.2）、v≈+0.2 时可见的竖直面：
  u=-0.36（近侧两墩外侧面）、u=+0.16（远侧两墩内侧面）、v=-0.16（-v 侧两墩内侧面）
因此在点云坐标系里，若真值原点为 C，则应观测到：
  u_min ≈ C_u - 0.36 ，u_max ≈ C_u + 0.16（远侧内侧面）或 C_u + 0.2884（网片远边）
  v_min ≈ C_v - 0.16（若只看内侧面）或 C_v - 0.36（若外侧面可见）
对两个候选原点分别打印观测极值与期望值的差：
  C1 = (4.00,1.85)                      （H_const）
  C2 = T_odom_map ∘ (4.00,1.85)         （旧口径 H_odom）
用法：python3 scripts/flat_truth_verdict.py [idx ...]
"""
import glob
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


def describe(cropped, origin, label, idx):
    rel = cropped[:, :2] - np.asarray(origin, dtype=float)
    u, v, z = rel[:, 0], rel[:, 1], cropped[:, 2]

    def stats(a):
        return "min=%+.3f p1=%+.3f p50=%+.3f p99=%+.3f max=%+.3f" % (
            a.min(), np.percentile(a, 1), np.percentile(a, 50),
            np.percentile(a, 99), a.max())

    print("  [%s] 原点=(%.3f,%.3f)" % (label, origin[0], origin[1]))
    print("     u: %s" % stats(u))
    print("     v: %s" % stats(v))
    print("     期望 u_min=-0.360 → 差 %+.3f | 期望 u_max=+0.160(远墩内侧面) → 差 %+.3f"
          % (u.min() + 0.36, np.percentile(u, 99) - 0.16))
    print("     期望 v_min=-0.160(-v墩内侧面) → 差 %+.3f | 期望 v_max=+0.160(+v墩内侧面) → 差 %+.3f"
          % (v.min() + 0.16, np.percentile(v, 99) - 0.16))
    # 各期望面命中点数
    hits = []
    for name, axis, val in (("u-0.36", u, -0.36), ("u+0.16", u, 0.16),
                            ("v-0.16", v, -0.16), ("v+0.16", v, 0.16),
                            ("u-0.2798", u, -0.2798), ("u+0.2798", u, 0.2798),
                            ("v-0.2798", v, -0.2798), ("v+0.2798", v, 0.2798)):
        m = np.abs(axis - val) <= 0.015
        hits.append("%s:%d" % (name, int(m.sum())))
    print("     命中(±0.015): " + " ".join(hits))
    hz, _ = np.histogram(z, bins=np.arange(0.44, 0.62, 0.01))
    print("     z 直方(0.01/格,0.44→0.61): %s" % hz.tolist())


def main():
    want = [int(a) for a in sys.argv[1:] if a.isdigit()] or [19, 25, 26, 27, 28]
    files = sorted(glob.glob(os.path.join(CLOUD, "frame_*.npz")))
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m
    for f in frames:
        if f["idx"] not in want:
            continue
        d = np.load(files[f["idx"]], allow_pickle=False)
        tmo = d["tf_map_odom"]
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        cam = np.array(f["sensor"]) - np.array([4.0, 1.85])
        print("=== idx=%d  点数=%d  相机相对(4.0,1.85)=(%.2f,%.2f)  tf_map_odom=(%+.3f,%+.3f,%+.4f)"
              % (f["idx"], cropped.shape[0], cam[0], cam[1],
                 float(tmo[0]), float(tmo[1]), float(tmo[5])))
        describe(cropped, (4.0, 1.85), "H_const", f["idx"])
        describe(cropped, f["truth"][:2], "H_odom ", f["idx"])
    return 0


if __name__ == "__main__":
    sys.exit(main())
