#!/usr/bin/env python3
"""平放"薄板高度带"扫描：band × partial_span_ratio 对精度/可用率的影响。

薄板 = [size_z - band, size_z + band] ∩ [z_min, z_max]，点数不足时退回整带。
"""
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


def load(directory, truth, prior):
    out = []
    for path in sorted(glob.glob(os.path.join(directory, 'frame_*.npz'))):
        d = np.load(path, allow_pickle=False)
        if not np.all(np.isfinite(d['tf_odom_cam'])):
            continue
        p = transform_points_3d(np.asarray(d['pts'], float), tf_to_mat(d['tf_odom_cam']))
        if abs(float(d['tf_odom_base'][2])) < 0.05:
            p = p.copy()
            p[:, 2] += 0.31
        om = invert_se2_pose(tf_to_se2(d['tf_map_odom']))
        out.append((p, compose_se2(om, prior), compose_se2(om, truth),
                    (float(d['tf_odom_cam'][0]), float(d['tf_odom_cam'][1]))))
    return out


def run(frames, band, ratio, max_d=1.6, size_z=0.52, fallback=True):
    errs, parts, fails = [], 0, 0
    for p, po, to, cam in frames:
        if math.hypot(cam[0] - to[0], cam[1] - to[1]) > max_d:
            continue
        zlo, zhi = 0.45, 0.60
        if band is not None:
            zlo = max(zlo, size_z - band)
            zhi = min(zhi, size_z + band)
        pr = TargetPriorSpec(TYPE_FLAT, po[0], po[1], po[2], 0.58, 0.58, size_z, zlo, zhi)
        r = fit_target(p, pr, FitParams(partial_span_ratio=ratio), sensor_xy=cam)
        if not r.ok and fallback and band is not None:
            pr = TargetPriorSpec(TYPE_FLAT, po[0], po[1], po[2], 0.58, 0.58, size_z, 0.45, 0.60)
            r = fit_target(p, pr, FitParams(partial_span_ratio=ratio), sensor_xy=cam)
        if not r.ok:
            fails += 1
            continue
        errs.append(math.hypot(r.x - to[0], r.y - to[1]))
        parts += 1 if r.partial else 0
    a = np.array(errs) if errs else np.array([float('nan')])
    return a, parts, fails


def main(directory, truth=(4.0, 1.85, 0.0), prior=(4.10, 1.90, 0.15)):
    frames = load(directory, truth, prior)
    print('%-6s %-6s %-4s %-4s %-4s %-7s %-7s %-7s %-6s' % (
        'band', 'ratio', 'n', 'part', 'fail', 'mean_e', 'p50_e', 'max_e', 'e<0.08'))
    cfgs = [(None, 0.88), (None, 0.70), (None, 0.60)]
    for band in (0.010, 0.015, 0.020, 0.030):
        for ratio in (0.88, 0.70, 0.60):
            cfgs.append((band, ratio))
    for band, ratio in cfgs:
        a, parts, fails = run(frames, band, ratio)
        ok = np.isfinite(a)
        if not ok.any():
            print('%-6s %-6.2f %-4d %-4d %-4d  -' % (band, ratio, 0, parts, fails))
            continue
        aa = a[ok]
        print('%-6s %-6.2f %-4d %-4d %-4d %-7.3f %-7.3f %-7.3f %-6.2f' % (
            'full' if band is None else '%.3f' % band, ratio, aa.size, parts, fails,
            aa.mean(), np.median(aa), aa.max(), float(np.mean(aa < 0.08))))


if __name__ == '__main__':
    main(sys.argv[1])
