#!/usr/bin/env python3
"""按"是否落在网片真实足迹内"拆分 z 分布，判断角墩能否用高度带分离。"""
import math
import sys

import numpy as np

sys.path.insert(0, '/mnt/d/导航/scripts')
from offline_flat_repro import (compose_se2, invert_se2_pose, tf_to_mat,  # noqa: E402
                                tf_to_se2)
from ranger_mini_v3_targetperception.se2 import transform_points_3d  # noqa: E402


def main(directory, truth=(4.0, 1.85, 0.0), prior=(4.10, 1.90, 0.15),
         size=0.58, z=(0.42, 0.62), max_d=1.6):
    import glob
    import os
    zs_in, zs_out, counts = [], [], []
    for path in sorted(glob.glob(os.path.join(directory, 'frame_*.npz'))):
        d = np.load(path, allow_pickle=False)
        if not np.all(np.isfinite(d['tf_odom_cam'])):
            continue
        pts = np.asarray(d['pts'], float)
        pts_odom = transform_points_3d(pts, tf_to_mat(d['tf_odom_cam']))
        if abs(float(d['tf_odom_base'][2])) < 0.05:
            pts_odom[:, 2] += 0.31
        odom_map = invert_se2_pose(tf_to_se2(d['tf_map_odom']))
        prior_odom = compose_se2(odom_map, prior)
        truth_odom = compose_se2(odom_map, truth)
        cam = (float(d['tf_odom_cam'][0]), float(d['tf_odom_cam'][1]))
        dist = math.hypot(cam[0] - truth_odom[0], cam[1] - truth_odom[1])
        if dist > max_d:
            continue
        band = (pts_odom[:, 2] >= z[0]) & (pts_odom[:, 2] <= z[1])
        roi = ((pts_odom[:, 0] - prior_odom[0]) ** 2
               + (pts_odom[:, 1] - prior_odom[1]) ** 2) <= (0.75 * size + 0.65) ** 2
        sel = pts_odom[band & roi]
        if len(sel) < 20:
            continue
        u = sel[:, 0] - truth_odom[0]
        v = sel[:, 1] - truth_odom[1]
        inside = (np.abs(u) <= 0.29) & (np.abs(v) <= 0.29)
        zs_in.append(sel[inside, 2])
        zs_out.append(sel[~inside, 2])
        counts.append((len(sel), int(inside.sum()), int((~inside).sum()), dist))

    zi = np.concatenate(zs_in) if zs_in else np.array([])
    zo = np.concatenate(zs_out) if zs_out else np.array([])
    print(f'frames={len(counts)}  pts_in_footprint={zi.size}  pts_outside={zo.size}')
    edges = np.arange(z[0], z[1] + 1e-9, 0.01)
    hi = np.histogram(zi, edges)[0]
    ho = np.histogram(zo, edges)[0]
    print('  z-bin   内(网片)  外(角墩等)')
    for k in range(len(edges) - 1):
        if hi[k] or ho[k]:
            print(f'  {edges[k]:.2f}-{edges[k+1]:.2f}   {hi[k]:5d}   {ho[k]:5d}')
    if zi.size:
        print('  in : p05=%.3f p50=%.3f p95=%.3f' % tuple(
            np.percentile(zi, [5, 50, 95])))
    if zo.size:
        print('  out: p05=%.3f p50=%.3f p95=%.3f' % tuple(
            np.percentile(zo, [5, 50, 95])))


if __name__ == '__main__':
    main(sys.argv[1])
