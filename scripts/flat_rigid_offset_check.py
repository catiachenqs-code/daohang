#!/usr/bin/env python3
"""派工单 #8 第 1 项（关键排除项）：检验"带内竖直结构相对真值是否存在整体刚体偏移"。

角墩是已知几何的实心块，其可见竖直面的期望位置（相对网片中心，网片朝向系）为：
  u = -0.36（近侧两墩的外侧面，相机在 -u 侧时可见）
  u = +0.16（远侧两墩的内侧面）
  v = -0.16（-v 侧两墩的内侧面，相机在 +v 侧时可见）
  v = +0.16（+v 侧两墩的内侧面，相机在 -v 侧时可见）
对每帧：把 z<0.515 的点（竖直结构）按最近期望面归类，取各面残差中位数，
得到观测相对期望的偏移矢量，并同时输出：
  - 世界/网片系下的偏移（若恒定 → 传感器标定或深度尺度问题）
  - 相机系下的偏移（若恒定 → 外参/杆臂问题）
  - tf_map_odom 与 tf_odom_cam（检查真值变换本身）
用法：python3 scripts/flat_rigid_offset_check.py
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
EXPECT_U = (-0.36, 0.16)
EXPECT_V = (-0.16, 0.16)
TOL = 0.08


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m

    files = sorted(glob.glob(os.path.join(CLOUD, "frame_*.npz")))
    print("idx | tf_map_odom(x,y,yaw) | tf_odom_cam(x,y,yaw) | 竖直面残差(网片系): "
          "u-0.36 u+0.16 v-0.16 v+0.16 | 偏移(网片系) | 偏移(相机系)")
    rows = []
    for f in frames:
        d = np.load(files[f["idx"]], allow_pickle=False)
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi)
        if cropped.shape[0] < 30:
            continue
        vert = cropped[cropped[:, 2] < 0.515]
        if vert.shape[0] < 20:
            continue
        tyaw = f["truth"][2]
        u_hat = np.array([math.cos(tyaw), math.sin(tyaw)])
        v_hat = np.array([-math.sin(tyaw), math.cos(tyaw)])
        rel = vert[:, :2] - np.array(f["truth"][:2])
        u = rel @ u_hat
        v = rel @ v_hat

        res = {}
        for name, (uu, vv, expect, axis) in {
            "u-0.36": (u, v, EXPECT_U[0], "u"),
            "u+0.16": (u, v, EXPECT_U[1], "u"),
            "v-0.16": (u, v, EXPECT_V[0], "v"),
            "v+0.16": (u, v, EXPECT_V[1], "v"),
        }.items():
            a = uu if axis == "u" else vv
            other = vv if axis == "u" else uu
            # 只取落在该面"横向范围"内的点（另一轴 |坐标| 在 0.10~0.42 之间，避开网片本体）
            m = (np.abs(a - expect) <= TOL) & (np.abs(other) >= 0.10) & (np.abs(other) <= 0.42)
            if int(m.sum()) < 8:
                res[name] = None
                continue
            res[name] = float(np.median(a[m]) - expect)

        # 合成偏移（网片系）：u 方向取两个 u 面的平均，v 方向取两个 v 面的平均
        du = [res[k] for k in ("u-0.36", "u+0.16") if res[k] is not None]
        dv = [res[k] for k in ("v-0.16", "v+0.16") if res[k] is not None]
        if not du or not dv:
            continue
        off_u = float(np.mean(du))
        off_v = float(np.mean(dv))
        # 相机系：相机朝向由 tf_odom_cam 的 yaw 给出
        cam_yaw = float(d["tf_odom_cam"][5]) if len(d["tf_odom_cam"]) > 5 else None
        tmo = d["tf_map_odom"]
        toc = d["tf_odom_cam"]
        off_world = off_u * u_hat + off_v * v_hat
        if cam_yaw is not None:
            c, s = math.cos(cam_yaw), math.sin(cam_yaw)
            off_cam = (c * off_world[0] + s * off_world[1],
                       -s * off_world[0] + c * off_world[1])
        else:
            off_cam = (float("nan"), float("nan"))
        rows.append((f["idx"], off_u, off_v, off_cam[0], off_cam[1]))
        print("%3d | (%.3f,%.3f,%.3f) | (%.3f,%.3f,%.3f) | %s | (%+.3f,%+.3f) | (%+.3f,%+.3f)" % (
            f["idx"], float(tmo[0]), float(tmo[1]), float(tmo[5]),
            float(toc[0]), float(toc[1]), float(toc[5]),
            " ".join("%s=%s" % (k, ("%+.3f" % v) if v is not None else "  --  ")
                     for k, v in res.items()),
            off_u, off_v, off_cam[0], off_cam[1]))

    if rows:
        a = np.array(rows)
        print("--- 汇总（%d 帧）" % len(rows))
        print("    网片系偏移 u: mean=%+.3f std=%.3f | v: mean=%+.3f std=%.3f"
              % (a[:, 1].mean(), a[:, 1].std(), a[:, 2].mean(), a[:, 2].std()))
        print("    相机系偏移 x: mean=%+.3f std=%.3f | y: mean=%+.3f std=%.3f"
              % (a[:, 3].mean(), a[:, 3].std(), a[:, 4].mean(), a[:, 4].std()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
