#!/usr/bin/env python3
"""派工单 #8 第 1 项（三方对账）：用角墩竖直面独立反推网片中心，判定真值口径与拟合偏差。

角墩与网片刚性固连（世界文件：角墩中心 ±0.26、边长 0.2 → 可见竖直面在网片系
u=-0.36 / u=+0.16 / v=-0.16 / v=+0.16）。因此可以由观测到的竖直面位置反推
网片中心在点云坐标系中的位置（仅用于诊断，不进入修复算法）：
    center_u = obs(u=-0.36) + 0.36 ； center_u = obs(u=+0.16) - 0.16
    center_v = obs(v=-0.16) + 0.16 ； center_v = obs(v=+0.16) - 0.16
输出三方对比：
    反推中心 vs H_odom 真值 / H_const 真值 / 拟合中心
用法：python3 scripts/flat_block_derived_center.py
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
PLANES = {"u-0.36": ("u", -0.36, +0.36), "u+0.16": ("u", 0.16, -0.16),
          "v-0.16": ("v", -0.16, +0.16), "v+0.16": ("v", 0.16, -0.16)}
TOL = 0.08


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    print("idx | 反推中心(u,v) | 与H_odom差 | 与H_const差 | 拟合中心误差(vs反推) | fit_ok/partial/span")
    rows = []
    for f in frames:
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        if cropped.shape[0] < 30:
            continue
        vert = cropped[cropped[:, 2] < 0.515]
        if vert.shape[0] < 20:
            continue

        # 反推中心：在点云坐标系下，先用 H_const 假设的网片朝向（世界轴，yaw≈0）投影
        yaw0 = 0.0
        u_hat = np.array([1.0, 0.0])
        v_hat = np.array([0.0, 1.0])
        rel = vert[:, :2] - np.array([4.0, 1.85])
        u = rel @ u_hat
        v = rel @ v_hat

        cu, cv = [], []
        for name, (axis, expect, delta) in PLANES.items():
            a = u if axis == "u" else v
            other = v if axis == "u" else u
            m = (np.abs(a - expect) <= TOL) & (np.abs(other) >= 0.10) & (np.abs(other) <= 0.42)
            if int(m.sum()) < 8:
                continue
            obs = float(np.median(a[m]))
            if axis == "u":
                cu.append(obs + delta)
            else:
                cv.append(obs + delta)
        if not cu or not cv:
            continue
        c_u, c_v = float(np.median(cu)), float(np.median(cv))
        derived = np.array([4.0 + c_u, 1.85 + c_v])

        truth_odom = np.array(f["truth"][:2])
        truth_const = np.array([4.0, 1.85])
        d_odom = float(np.linalg.norm(derived - truth_odom))
        d_const = float(np.linalg.norm(derived - truth_const))

        r, err_old, _ = L.eval_frame(f, params)
        fit_c = np.array([r.x, r.y]) if r.ok else None
        d_fit = float(np.linalg.norm(fit_c - derived)) if fit_c is not None else float("nan")
        rows.append((f["idx"], d_odom, d_const, d_fit, r.ok, r.partial, r.span_x, r.span_y))
        print("%3d | (%+.3f,%+.3f) | %.3f | %.3f | %.3f | %s/%s/(%.2f,%.2f)" % (
            f["idx"], c_u, c_v, d_odom, d_const, d_fit,
            "ok" if r.ok else "fail", r.partial if r.ok else "-", r.span_x, r.span_y))

    if rows:
        a = np.array([[r[1], r[2], r[3]] for r in rows])
        print("--- 汇总（%d 帧）" % len(rows))
        print("    反推中心 vs H_odom : mean=%.3f max=%.3f" % (a[:, 0].mean(), a[:, 0].max()))
        print("    反推中心 vs H_const: mean=%.3f max=%.3f" % (a[:, 1].mean(), a[:, 1].max()))
        ok = [r for r in rows if r[4]]
        if ok:
            b = np.array([r[3] for r in ok])
            print("    拟合中心 vs 反推中心（%d 个 ok 帧）: mean=%.3f max=%.3f"
                  % (len(ok), np.nanmean(b), np.nanmax(b)))
            full = [r for r in ok if not r[5]]
            if full:
                c = np.array([r[3] for r in full])
                print("    其中完整帧（%d）: mean=%.3f max=%.3f"
                      % (len(full), np.nanmean(c), np.nanmax(c)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
