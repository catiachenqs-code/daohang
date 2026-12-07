#!/usr/bin/env python3
"""P1 平放锁定偏差的离线定点复现（真实点云 → fit_target 分支归因）。

输入：``wsl_cloud_capture.py`` 落盘的 frame_*.npz（含原始 /depth/points 与 TF）。
输出：逐帧的
  * 当前参数下的拟合中心 / 与真值的偏差 / partial 标记；
  * 角墩污染量化：局部坐标系内 |u|>half+|余量| 或 |v|>half 的点数与范围；
  * 三个对照变体：
      A 现参数（基准）
      B z_min 抬到 0.51（把 0.50 的角墩顶面踢出高度带）
      C partial_span_ratio=0.0（禁止半中心外推，全部按全可见求包围盒中心）
      D partial_span_ratio=1.0（强制走半中心外推）
用这些对照直接判定 0.23–0.39 m 偏差的主项是"外推方向"还是"角墩顶面"。

用法：
  python3 offline_flat_repro.py --dir /tmp/m2_capture --truth 4.00 1.85 0.00 \
      --prior 4.10 1.90 0.15 --max-frames 400
"""
import argparse
import glob
import math
import os

import numpy as np

from ranger_mini_v3_targetperception.fitting import (FitParams, TargetPriorSpec,
                                                     fit_target, TYPE_FLAT)
from ranger_mini_v3_targetperception.se2 import (transform_to_matrix44,
                                                 transform_points_3d, compose_se2,
                                                 quat_to_yaw)


def tf_to_mat(tf7):
    x, y, z, qx, qy, qz, qw = [float(v) for v in tf7]
    return transform_to_matrix44(x, y, z, qx, qy, qz, qw)


def tf_to_se2(tf7):
    return (float(tf7[0]), float(tf7[1]), quat_to_yaw(tf7[3], tf7[4], tf7[5], tf7[6]))


def invert_se2_pose(p):
    x, y, yaw = p
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, -yaw)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--truth', nargs=3, type=float, default=[4.00, 1.85, 0.00])
    ap.add_argument('--prior', nargs=3, type=float, default=[4.10, 1.90, 0.15])
    ap.add_argument('--size', nargs=2, type=float, default=[0.58, 0.58])
    ap.add_argument('--z-min', type=float, default=0.45)
    ap.add_argument('--z-max', type=float, default=0.60)
    ap.add_argument('--base-height', type=float, default=0.31)
    ap.add_argument('--max-frames', type=int, default=400)
    ap.add_argument('--dump', default='')
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, 'frame_*.npz')))[:args.max_frames]
    if not files:
        print('no frames')
        return

    params = FitParams()
    roi_radius = 0.75 * max(args.size) + params.roi_margin_m
    tx, ty, tyaw = args.truth

    rows = []
    for path in files:
        d = np.load(path, allow_pickle=False)
        pts = np.asarray(d['pts'], dtype=float)
        if pts.shape[0] == 0:
            continue
        tf_map_odom = d['tf_map_odom']
        tf_odom_cam = d['tf_odom_cam']
        tf_odom_base = d['tf_odom_base']
        if not np.all(np.isfinite(tf_odom_cam)) or not np.all(np.isfinite(tf_map_odom)):
            continue

        # ---- 与 node.py::_on_cloud 完全一致的预处理
        mat = tf_to_mat(tf_odom_cam)
        pts_odom = transform_points_3d(pts, mat)
        if abs(float(tf_odom_base[2])) < 0.05:
            pts_odom = pts_odom.copy()
            pts_odom[:, 2] += args.base_height

        # ---- 先验 map -> odom
        odom_map = invert_se2_pose(tf_to_se2(tf_map_odom))   # odom -> map 的逆
        prior_odom = compose_se2(odom_map, tuple(args.prior))

        def make_prior(z_min):
            return TargetPriorSpec(target_type=TYPE_FLAT,
                                   rough_x=prior_odom[0], rough_y=prior_odom[1],
                                   rough_yaw=prior_odom[2],
                                   size_x=args.size[0], size_y=args.size[1],
                                   size_z=0.52, z_min=z_min, z_max=args.z_max)

        prior = make_prior(args.z_min)
        sensor_xy = (float(tf_odom_cam[0]), float(tf_odom_cam[1]))

        # ---- 真值 map -> odom
        truth_odom = compose_se2(odom_map, (tx, ty, tyaw))

        def run(p, pr=None):
            r = fit_target(pts_odom, pr if pr is not None else prior, p,
                           sensor_xy=sensor_xy)
            if not r.ok:
                return r, None, None
            err = math.hypot(r.x - truth_odom[0], r.y - truth_odom[1])
            return r, err, r.partial

        base, err, _ = run(params)                                   # A 基准
        prior_no_pier = make_prior(max(0.51, args.z_min))
        B, errB, _ = run(params, prior_no_pier)                       # B 踢掉角墩顶面
        pC = FitParams(partial_span_ratio=0.0)
        C, errC, _ = run(pC)                                          # C 禁止外推
        pD = FitParams(partial_span_ratio=1.0)
        D, errD, _ = run(pD)                                          # D 强制外推
        E, errE, _ = run(pC, prior_no_pier)                           # E 去角墩 + 禁外推

        # ---- 角墩污染量化：以真值位姿为参考系，统计超出网片半宽的点
        c, s = math.cos(tyaw), math.sin(tyaw)
        rel = pts_odom[:, :2] - np.array([truth_odom[0], truth_odom[1]])
        u = c * rel[:, 0] + s * rel[:, 1]
        v = -s * rel[:, 0] + c * rel[:, 1]
        hx, hy = 0.5 * args.size[0], 0.5 * args.size[1]
        in_band = (pts_odom[:, 2] >= prior.z_min) & (pts_odom[:, 2] <= prior.z_max)
        r2 = (pts_odom[:, 0] - prior.rough_x) ** 2 + (pts_odom[:, 1] - prior.rough_y) ** 2
        in_roi = in_band & (r2 <= roi_radius ** 2)
        outside = in_roi & ((np.abs(u) > hx + 0.02) | (np.abs(v) > hy + 0.02))
        dist_cam = math.hypot(float(tf_odom_cam[0]) - truth_odom[0],
                              float(tf_odom_cam[1]) - truth_odom[1])

        rows.append(dict(
            f=os.path.basename(path), n=int(pts.shape[0]), roi=int(np.sum(in_roi)),
            out_pier=int(np.sum(outside)),
            u_out=float(np.max(np.abs(u[outside]))) if np.any(outside) else 0.0,
            cam_d=dist_cam, base_ok=base.ok, base_err=err,
            base_partial=bool(base.partial) if base.ok else None,
            base_span=(base.span_x, base.span_y) if base.ok else None,
            B_ok=B.ok, B_err=errB, C_ok=C.ok, C_err=errC,
            D_ok=D.ok, D_err=errD, E_ok=E.ok, E_err=errE))

    rows.sort(key=lambda r: r['cam_d'])
    hdr = ('%-22s %5s %4s %4s %6s %5s %2s %7s %5s %9s | %2s %7s %2s %7s %2s %7s %2s %7s'
           % ('frame', 'n', 'roi', 'pier', 'umax', 'camd', 'ok', 'err', 'part', 'span',
              'B', 'eB', 'C', 'eC', 'D', 'eD', 'E', 'eE'))
    print(hdr)
    for r in rows[:80]:
        if r['roi'] < 15:
            continue
        print('%-22s %5d %4d %4d %6.3f %5.2f %2s %7.3f %5s %9s | %2s %7s %2s %7s %2s %7s %2s %7s'
              % (r['f'], r['n'], r['roi'], r['out_pier'], r['u_out'], r['cam_d'],
                 'Y' if r['base_ok'] else '-',
                 r['base_err'] if r['base_err'] is not None else float('nan'),
                 r['base_partial'], r['base_span'],
                 'Y' if r['B_ok'] else '-', _fmt(r['B_err']),
                 'Y' if r['C_ok'] else '-', _fmt(r['C_err']),
                 'Y' if r['D_ok'] else '-', _fmt(r['D_err']),
                 'Y' if r['E_ok'] else '-', _fmt(r['E_err'])))

    def stat(key):
        vals = [r[key] for r in rows if r[key] is not None]
        if not vals:
            return 'n=0'
        a = np.asarray(vals, dtype=float)
        return 'n=%d mean=%.3f p50=%.3f max=%.3f' % (a.size, a.mean(), np.median(a), a.max())

    print('\n== 误差统计（每帧对真值）==')
    for key, name in (('base_err', 'A 现参数'), ('B_err', 'B 去角墩顶面'),
                      ('C_err', 'C 禁外推'), ('D_err', 'D 强制外推'),
                      ('E_err', 'E 去角墩+禁外推')):
        print('%-14s %s' % (name, stat(key)))

    if args.dump:
        with open(args.dump, 'w', encoding='utf-8') as fh:
            fh.write(hdr + '\n')
            for r in rows:
                fh.write(repr(r) + '\n')
        print('dump ->', args.dump)


def _fmt(v):
    return '%.3f' % v if v is not None else 'nan'


if __name__ == '__main__':
    main()
