#!/usr/bin/env python3
"""派工单 #8 第 1 项：量化"点云用最新 TF 变换"造成的时间错位误差。

观测事实（scripts/flat_block_derived_center.py）：由角墩竖直面反推的网片中心在
静止帧里稳定在 (4.0,1.85)+(+0.004,+0.023)，但在运动帧里抖动达 ±7 cm。
本脚本检验抖动是否可由"TF 比点云新 Δt"解释：
    e_i = 反推中心_i - (4.00,1.85)   ≈   (v_i + ω_i × r_i) · Δt
其中 v_i、ω_i 为相机在 odom 中的线/角速度（由相邻帧差分得到），
r_i = 观测点相对相机的位置矢量。
输出全局最小二乘 Δt、逐帧 Δt 分布、以及扣除 Δt 后的残差 RMS。
用法：python3 scripts/flat_tf_skew_estimate.py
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
PLANES = {"u-0.36": ("u", -0.36, +0.36), "u+0.16": ("u", 0.16, -0.16),
          "v-0.16": ("v", -0.16, +0.16), "v+0.16": ("v", 0.16, -0.16)}
TOL = 0.08


def derived_center(cropped):
    vert = cropped[cropped[:, 2] < 0.515]
    if vert.shape[0] < 20:
        return None
    rel = vert[:, :2] - np.array([4.0, 1.85])
    u, v = rel[:, 0], rel[:, 1]
    cu, cv = [], []
    for name, (axis, expect, delta) in PLANES.items():
        a = u if axis == "u" else v
        other = v if axis == "u" else u
        m = (np.abs(a - expect) <= TOL) & (np.abs(other) >= 0.10) & (np.abs(other) <= 0.42)
        if int(m.sum()) < 8:
            continue
        obs = float(np.median(a[m]))
        (cu if axis == "u" else cv).append(obs + delta)
    if not cu or not cv:
        return None
    return np.array([4.0 + float(np.median(cu)), 1.85 + float(np.median(cv))])


def main():
    files = sorted(glob.glob(os.path.join(CLOUD, "frame_*.npz")))
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    stamps, cam_xy, cam_yaw = [], [], []
    for f in frames:
        d = np.load(files[f["idx"]], allow_pickle=False)
        stamps.append(float(d["stamp"]))
        cam_xy.append(np.array([float(d["tf_odom_cam"][0]), float(d["tf_odom_cam"][1])]))
        cam_yaw.append(float(d["tf_odom_cam"][5]))
    stamps = np.array(stamps)
    cam_xy = np.array(cam_xy)
    cam_yaw = np.array(cam_yaw)

    rows = []
    for k, f in enumerate(frames):
        if k == 0 or k == len(frames) - 1:
            continue
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        if cropped.shape[0] < 30:
            continue
        dc = derived_center(cropped)
        if dc is None:
            continue
        dt = stamps[k + 1] - stamps[k - 1]
        if dt <= 1e-6:
            continue
        v = (cam_xy[k + 1] - cam_xy[k - 1]) / dt
        w = (cam_yaw[k + 1] - cam_yaw[k - 1]) / dt
        r = dc - cam_xy[k]
        # ω × r （二维：ω 沿 z）
        m = np.array([v[0] - w * r[1], v[1] + w * r[0]])
        e = dc - np.array([4.0, 1.85])
        mm = float(m @ m)
        if mm < 1e-6:
            continue
        rows.append((f["idx"], e[0], e[1], m[0], m[1], float(e @ m) / mm,
                     float(np.hypot(v[0], v[1])), float(w), float(stamps[k])))

    if not rows:
        print("无可用帧")
        return 0
    arr = np.array([[r[1], r[2], r[3], r[4]] for r in rows])
    num = float(np.sum(arr[:, 0] * arr[:, 2] + arr[:, 1] * arr[:, 3]))
    den = float(np.sum(arr[:, 2] ** 2 + arr[:, 3] ** 2))
    dt_fit = num / den
    res = arr[:, :2] - dt_fit * arr[:, 2:]
    print("帧数=%d" % len(rows))
    print("全局最小二乘 Δt = %+.3f s" % dt_fit)
    print("扣除 Δt 前 |e| RMS = %.3f m" % float(np.sqrt(np.mean(arr[:, 0] ** 2 + arr[:, 1] ** 2))))
    print("扣除 Δt 后 |e| RMS = %.3f m" % float(np.sqrt(np.mean(res[:, 0] ** 2 + res[:, 1] ** 2))))
    dts = np.array([r[5] for r in rows])
    print("逐帧 Δt: 中位=%+.3f 均值=%+.3f 标准差=%.3f" % (np.median(dts), dts.mean(), dts.std()))
    print("idx | e(x,y) | 预测方向 m(x,y) | 逐帧Δt | |v| | ω")
    for r in rows:
        print("%3d | (%+.3f,%+.3f) | (%+.3f,%+.3f) | %+.3f | %.3f | %+.3f" % (
            r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
