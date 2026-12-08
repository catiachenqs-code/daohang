#!/usr/bin/env python3
"""派工单 #8 第 1 项：实锤 _fit_flat 完整帧 y 向系统性偏负的根因。

对 103 帧中所有"完整帧"（partial=False），在拟合出的 yaw 下把带内点投影到
(u, v)，按高度把点分成两类：
  - mesh  ：z ∈ [0.50, 0.55]  （网片本体，真实 z≈0.52）
  - support：z ∈ [0.45, 0.50)  （角墩顶沿，真实顶面 z=0.50）
然后分别给出：
  1. 全带 1%/99% 分位边界（= 现行算法的 u_lo/u_hi/v_lo/v_hi）
  2. 仅 mesh 点的 1%/99% 边界
  3. 仅 support 点的边界与点数
  4. 各边界到真值边界的偏差（正 = 往外多算，负 = 少算）
  5. 剔除 support 后的中心误差（直接验证根因 a）
用法：python3 scripts/flat_bias_rootcause.py [--verbose]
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
MESH_LO, MESH_HI = 0.50, 0.55
HALF = 0.5 * 0.575  # 真实网片半宽


def main():
    verbose = "--verbose" in sys.argv
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    params = FitParams()
    roi_radius = 0.75 * max(SIZE) + params.roi_margin_m

    print("idx | err  | err_noSup | n_all n_mesh n_sup | dU_lo dU_hi dV_lo dV_hi (全带边界-真值边界, m)"
          " | 中心偏移矢量(全带) | 中心偏移矢量(仅mesh)")
    rows = []
    for f in frames:
        r, err, _ = L.eval_frame(f, params)
        if not r.ok or r.partial:
            continue
        prior = f["prior"]
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(prior.rough_x, prior.rough_y),
                                      roi_radius=roi_radius)
        raw_xy = cropped[:, :2]
        clean_xy = denoise_xy(raw_xy, cell_size=params.denoise_cell_m,
                              min_neighbors=params.denoise_min_pts)
        # denoise_xy 只返回 xy，无法回溯 z；用最近邻把 z 贴回去
        from scipy.spatial import cKDTree  # noqa
        tree = cKDTree(raw_xy)
        _, nn = tree.query(clean_xy, k=1)
        z = cropped[nn, 2]

        yaw = r.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        u_hat = np.array([c, s])
        v_hat = np.array([-s, c])
        truth = np.array(f["truth"][:2])
        rel = clean_xy - truth
        u = rel @ u_hat
        v = rel @ v_hat

        is_mesh = (z >= MESH_LO) & (z <= MESH_HI)
        is_sup = (z >= Z_MIN) & (z < MESH_LO)

        def bounds(a):
            if a.size < 5:
                return None
            return float(np.percentile(a, 1)), float(np.percentile(a, 99))

        bu = bounds(u)
        bv = bounds(v)
        mu = bounds(u[is_mesh])
        mv = bounds(v[is_mesh])
        if bu is None or bv is None:
            continue

        cu_all = 0.5 * (bu[0] + bu[1])
        cv_all = 0.5 * (bv[0] + bv[1])
        if mu is not None and mv is not None:
            cu_m = 0.5 * (mu[0] + mu[1])
            cv_m = 0.5 * (mv[0] + mv[1])
            err_nosup = math.hypot(cu_m, cv_m)
        else:
            cu_m = cv_m = float("nan")
            err_nosup = float("nan")

        off_all = cu_all * u_hat + cv_all * v_hat
        off_m = cu_m * u_hat + cv_m * v_hat
        rows.append((f["idx"], err, err_nosup, int(u.size), int(is_mesh.sum()),
                     int(is_sup.sum()), bu, bv, mu, mv, off_all, off_m))

        print("%3d | %.3f | %.3f | %5d %5d %5d | %+.3f %+.3f %+.3f %+.3f | (%+.3f, %+.3f) | (%+.3f, %+.3f)" % (
            f["idx"], err, err_nosup, u.size, int(is_mesh.sum()), int(is_sup.sum()),
            bu[0] + HALF, bu[1] - HALF, bv[0] + HALF, bv[1] - HALF,
            off_all[0], off_all[1], off_m[0], off_m[1]))

        if verbose:
            print("      span all=(%.3f,%.3f) mesh=(%.3f,%.3f) sup点u范围=%s v范围=%s" % (
                bu[1] - bu[0], bv[1] - bv[0],
                (mu[1] - mu[0]) if mu else float("nan"),
                (mv[1] - mv[0]) if mv else float("nan"),
                (round(float(u[is_sup].min()), 3), round(float(u[is_sup].max()), 3)) if is_sup.any() else None,
                (round(float(v[is_sup].min()), 3), round(float(v[is_sup].max()), 3)) if is_sup.any() else None))

    if not rows:
        print("没有完整帧")
        return 0
    e_all = np.array([r[1] for r in rows])
    e_ns = np.array([r[2] for r in rows])
    print("--- 汇总（%d 个完整帧）" % len(rows))
    print("全带中心误差  mean=%.3f max=%.3f" % (np.nanmean(e_all), np.nanmax(e_all)))
    print("仅mesh中心误差 mean=%.3f max=%.3f" % (np.nanmean(e_ns), np.nanmax(e_ns)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
