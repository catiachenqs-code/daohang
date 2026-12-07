#!/usr/bin/env python3
"""逐帧打印：不同高度带内的点数及其在真值足迹内的分布。"""
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, '/mnt/d/导航/scripts')
from offline_flat_repro import (compose_se2, invert_se2_pose, tf_to_mat,  # noqa: E402
                                tf_to_se2)
from ranger_mini_v3_targetperception.se2 import transform_points_3d  # noqa: E402


def main(directory, truth=(4.0, 1.85, 0.0), prior=(4.10, 1.90, 0.15), max_d=1.6):
    print('%-14s %5s %5s %5s %5s %5s   %s' % (
        'frame', 'd', 'n450', 'n490', 'n505', 'n520', 'z_p50 in-footprint'))
    for path in sorted(glob.glob(os.path.join(directory, 'frame_*.npz'))):
        d = np.load(path, allow_pickle=False)
        if not np.all(np.isfinite(d['tf_odom_cam'])):
            continue
        pts = np.asarray(d['pts'], float)
        p = transform_points_3d(pts, tf_to_mat(d['tf_odom_cam']))
        if abs(float(d['tf_odom_base'][2])) < 0.05:
            p = p.copy()
            p[:, 2] += 0.31
        odom_map = invert_se2_pose(tf_to_se2(d['tf_map_odom']))
        po = compose_se2(odom_map, prior)
        to = compose_se2(odom_map, truth)
        cam = (float(d['tf_odom_cam'][0]), float(d['tf_odom_cam'][1]))
        dist = math.hypot(cam[0] - to[0], cam[1] - to[1])
        if dist > max_d:
            continue
        roi = ((p[:, 0] - po[0]) ** 2 + (p[:, 1] - po[1]) ** 2) <= 1.085 ** 2
        sub = p[roi]
        u = sub[:, 0] - to[0]
        v = sub[:, 1] - to[1]
        inside = (np.abs(u) <= 0.25) & (np.abs(v) <= 0.25)
        cnt = [int(np.sum((sub[:, 2] >= z) & (sub[:, 2] <= 0.60))) for z in
               (0.45, 0.49, 0.505, 0.52)]
        zp50 = np.median(sub[inside, 2]) if inside.any() else float('nan')
        print('%-14s %5.2f %5d %5d %5d %5d   %.3f (in=%d)' % (
            os.path.basename(path), dist, cnt[0], cnt[1], cnt[2], cnt[3], zp50,
            int(inside.sum())))


if __name__ == '__main__':
    main(sys.argv[1])
