#!/usr/bin/env python3
"""扫描"平放高度带下限"，验证把角墩（z<=0.51）踢掉后拟合精度与可用率。"""
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, '/mnt/d/导航/scripts')
from offline_flat_repro import (compose_se2, invert_se2_pose, tf_to_mat,  # noqa: E402
                                tf_to_se2)
from ranger_mini_v3_targetperception.fitting import (FitParams, TargetPriorSpec,  # noqa: E402
                                                     fit_target, TYPE_FLAT)
from ranger_mini_v3_targetperception.se2 import transform_points_3d  # noqa: E402


def main(directory, truth=(4.0, 1.85, 0.0), prior=(4.10, 1.90, 0.15),
         z_hi=0.60, max_d=1.6):
    frames = []
    for path in sorted(glob.glob(os.path.join(directory, 'frame_*.npz'))):
        d = np.load(path, allow_pickle=False)
        if not np.all(np.isfinite(d['tf_odom_cam'])):
            continue
        pts = np.asarray(d['pts'], float)
        pts_odom = transform_points_3d(pts, tf_to_mat(d['tf_odom_cam']))
        if abs(float(d['tf_odom_base'][2])) < 0.05:
            pts_odom = pts_odom.copy()
            pts_odom[:, 2] += 0.31
        odom_map = invert_se2_pose(tf_to_se2(d['tf_map_odom']))
        frames.append((pts_odom, compose_se2(odom_map, prior),
                       compose_se2(odom_map, truth),
                       (float(d['tf_odom_cam'][0]), float(d['tf_odom_cam'][1]))))

    print('%-8s %-5s %-4s %-7s %-7s %-7s %-6s' % (
        'z_min', 'ok', 'part', 'mean_e', 'p50_e', 'max_e', 'med_n'))
    for z_min in (0.45, 0.49, 0.50, 0.505, 0.51, 0.515, 0.52):
        errs, parts, npts = [], 0, []
        for pts_odom, prior_odom, truth_odom, cam in frames:
            dist = math.hypot(cam[0] - truth_odom[0], cam[1] - truth_odom[1])
            if dist > max_d:
                continue
            pr = TargetPriorSpec(TYPE_FLAT, prior_odom[0], prior_odom[1],
                                 prior_odom[2], 0.58, 0.58, 0.52, z_min, z_hi)
            r = fit_target(pts_odom, pr, FitParams(), sensor_xy=cam)
            if not r.ok:
                continue
            errs.append(math.hypot(r.x - truth_odom[0], r.y - truth_odom[1]))
            parts += 1 if r.partial else 0
            npts.append(r.n_inliers)
        if not errs:
            print('%-8.3f %-5d -' % (z_min, 0))
            continue
        a = np.array(errs)
        print('%-8.3f %-5d %-4d %-7.3f %-7.3f %-7.3f %-6d' % (
            z_min, a.size, parts, a.mean(), np.median(a), a.max(),
            int(np.median(npts))))


if __name__ == '__main__':
    main(sys.argv[1])
