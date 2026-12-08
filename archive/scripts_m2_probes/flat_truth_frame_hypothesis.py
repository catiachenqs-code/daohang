#!/usr/bin/env python3
"""派工单 #8 第 1 项：判定回放真值坐标系是否用错。

对比两种真值假设下的"角墩竖直面残差"：
  H_odom  现行：truth_odom = T_odom_map ∘ (4.00,1.85,0)，T_odom_map 由 tf_map_odom 求逆
  H_const 真值恒为 (4.00,1.85,0)（即点云所在坐标系里网片就在这个位置）
若 H_const 的残差显著更小且与 tf_map_odom 无关，说明回放把 map/odom 关系用错了，
此前"完整帧自身偏差 0.061~0.120 m"的结论需要重算。
用法：python3 scripts/flat_truth_frame_hypothesis.py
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
from ranger_mini_v3_targetperception.se2 import transform_points_3d  # noqa: E402

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
EXPECT = {"u-0.36": ("u", -0.36), "u+0.16": ("u", 0.16),
          "v-0.16": ("v", -0.16), "v+0.16": ("v", 0.16)}
TOL = 0.08


def residuals(cropped, truth_xy, yaw):
    u_hat = np.array([math.cos(yaw), math.sin(yaw)])
    v_hat = np.array([-math.sin(yaw), math.cos(yaw)])
    rel = cropped[:, :2] - np.asarray(truth_xy, dtype=float)
    u = rel @ u_hat
    v = rel @ v_hat
    out = {}
    for name, (axis, expect) in EXPECT.items():
        a = u if axis == "u" else v
        other = v if axis == "u" else u
        m = (np.abs(a - expect) <= TOL) & (np.abs(other) >= 0.10) & (np.abs(other) <= 0.42)
        out[name] = float(np.median(a[m]) - expect) if int(m.sum()) >= 8 else None
    return out


def main():
    files = sorted(glob.glob(os.path.join(CLOUD, "frame_*.npz")))
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    print("idx | tf_map_odom(x,y,yaw) | H_odom 残差(u,v) | H_const 残差(u,v)")
    rows = []
    for f in frames:
        d = np.load(files[f["idx"]], allow_pickle=False)
        tmo = d["tf_map_odom"]
        # 用同一批点（H_odom 口径已在 load_frames 里变换好）
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(f["prior"].rough_x, f["prior"].rough_y),
                                      roi_radius=roi)
        if cropped.shape[0] < 30:
            continue
        vert = cropped[cropped[:, 2] < 0.515]
        if vert.shape[0] < 20:
            continue

        r_odom = residuals(vert, f["truth"][:2], f["truth"][2])
        # H_const：点云已在"网片恒定"坐标系里，真值直接取 (4.0,1.85,0)、朝向 0
        r_const = residuals(vert, (4.0, 1.85), 0.0)

        def agg(r):
            du = [r[k] for k in ("u-0.36", "u+0.16") if r[k] is not None]
            dv = [r[k] for k in ("v-0.16", "v+0.16") if r[k] is not None]
            if not du or not dv:
                return None
            return float(np.mean(du)), float(np.mean(dv))

        a = agg(r_odom)
        b = agg(r_const)
        if a is None or b is None:
            continue
        rows.append((f["idx"], float(tmo[0]), float(tmo[1]), a[0], a[1], b[0], b[1]))
        print("%3d | (%+.3f,%+.3f,%+.3f) | (%+.3f,%+.3f) | (%+.3f,%+.3f)" % (
            f["idx"], float(tmo[0]), float(tmo[1]), float(tmo[5]), a[0], a[1], b[0], b[1]))

    if rows:
        arr = np.array(rows)
        print("--- 汇总（%d 帧）" % len(rows))
        print("    H_odom : |残差| 均值 u=%.3f v=%.3f  RMS=%.3f"
              % (np.abs(arr[:, 3]).mean(), np.abs(arr[:, 4]).mean(),
                 float(np.sqrt(np.mean(arr[:, 3] ** 2 + arr[:, 4] ** 2)))))
        print("    H_const: |残差| 均值 u=%.3f v=%.3f  RMS=%.3f"
              % (np.abs(arr[:, 5]).mean(), np.abs(arr[:, 6]).mean(),
                 float(np.sqrt(np.mean(arr[:, 5] ** 2 + arr[:, 6] ** 2)))))
        print("    相关性: corr(tf_map_odom.x, H_odom.u)=%.3f ; corr(tf_map_odom.x, H_const.u)=%.3f"
              % (float(np.corrcoef(arr[:, 1], arr[:, 3])[0, 1]),
                 float(np.corrcoef(arr[:, 1], arr[:, 5])[0, 1])))
    return 0


if __name__ == "__main__":
    sys.exit(main())
