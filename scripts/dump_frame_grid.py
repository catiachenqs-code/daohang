#!/usr/bin/env python3
"""打印单帧裁剪点在真值坐标系下的 ASCII 占据栅格，判断 ROI 里到底是什么。"""
import math
import sys

import numpy as np

sys.path.insert(0, '/mnt/d/导航/scripts')
from offline_flat_repro import (compose_se2, invert_se2_pose, tf_to_mat,  # noqa: E402
                                tf_to_se2)
from ranger_mini_v3_targetperception.se2 import transform_points_3d  # noqa: E402


def main(path, truth=(4.0, 1.85, 0.0), prior=(4.10, 1.90, 0.15), size=0.58,
         z=(0.45, 0.60)):
    d = np.load(path, allow_pickle=False)
    pts = np.asarray(d['pts'], float)
    pts_odom = transform_points_3d(pts, tf_to_mat(d['tf_odom_cam']))
    if abs(float(d['tf_odom_base'][2])) < 0.05:
        pts_odom[:, 2] += 0.31
    odom_map = invert_se2_pose(tf_to_se2(d['tf_map_odom']))
    prior_odom = compose_se2(odom_map, prior)
    truth_odom = compose_se2(odom_map, truth)
    cam = (float(d['tf_odom_cam'][0]), float(d['tf_odom_cam'][1]))

    band = (pts_odom[:, 2] >= z[0]) & (pts_odom[:, 2] <= z[1])
    roi = ((pts_odom[:, 0] - prior_odom[0]) ** 2
           + (pts_odom[:, 1] - prior_odom[1]) ** 2) <= (0.75 * size + 0.65) ** 2
    sel = pts_odom[band & roi]
    u = sel[:, 0] - truth_odom[0]
    v = sel[:, 1] - truth_odom[1]
    print(f'{path.split("/")[-1]}  roi_pts={len(sel)} cam=({cam[0]:.2f},{cam[1]:.2f}) '
          f'cam_d={math.hypot(cam[0]-truth_odom[0], cam[1]-truth_odom[1]):.2f}')
    print(f'  u range [{u.min():.3f},{u.max():.3f}]  v range [{v.min():.3f},{v.max():.3f}]'
          f'  z range [{sel[:,2].min():.3f},{sel[:,2].max():.3f}]')
    step = 0.05
    ui = ((u + 0.80) / step).astype(int)
    vi = ((v + 0.80) / step).astype(int)
    grid = np.zeros((33, 33), int)
    for a, b in zip(ui, vi):
        if 0 <= a < 33 and 0 <= b < 33:
            grid[a, b] += 1
    chars = ' .:-=+*#%@'
    print('    v-> (south at left), u-> (up);  | = 网片真实边界')
    for a in range(32, -1, -1):
        row = ''
        for b in range(33):
            n = grid[a, b]
            ch = chars[min(len(chars) - 1, int(math.log2(n + 1)))]
            row += ch
        uu = a * step - 0.80
        mark = '|' if abs(abs(uu) - 0.29) < step / 2 else ' '
        print(f'{uu:+.2f}{mark}{row}')
    print('      ' + ''.join(
        '|' if abs(abs(b * step - 0.80) - 0.29) < step / 2 else ' ' for b in range(33)))


if __name__ == '__main__':
    for p in sys.argv[1:]:
        main(p)
