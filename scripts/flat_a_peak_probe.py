#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""#11 探针：打印指定帧在 u/v 投影上的所有候选峰及其尖锐度 / z 跨度。

用途：标定"竖直面峰"与"角墩顶面平台峰"的判据阈值（PEAK_SHARP / MIN_FACE_ZSPAN）。
只读诊断，不改任何源码。
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import flat_a_datadriven_p11 as m  # noqa: E402


def peaks_of(proj, z):
    lo, hi = float(proj.min()), float(proj.max())
    nb = int((hi - lo) / m.BIN_M) + 1
    cnt = np.bincount(np.floor((proj - lo) / m.BIN_M).astype(int), minlength=nb)
    out = []
    for b in range(nb):
        if cnt[b] < m.MIN_FACE_PTS:
            continue
        left = cnt[b - 1] if b > 0 else 0
        right = cnt[b + 1] if b < nb - 1 else 0
        if cnt[b] >= left and cnt[b] >= right:
            centre = lo + (b + 0.5) * m.BIN_M
            narrow = np.abs(proj - centre) <= 1.5 * m.BIN_M
            if int(narrow.sum()) < m.MIN_FACE_PTS:
                continue
            med = float(np.median(proj[narrow]))
            narrow = np.abs(proj - med) <= 1.5 * m.BIN_M
            wide = np.abs(proj - med) <= 0.06
            zz = z[narrow]
            zspan = float(np.percentile(zz, 95) - np.percentile(zz, 5))
            out.append((med, int(narrow.sum()), int(wide.sum()),
                        float(narrow.sum()) / max(1, int(wide.sum())), zspan))
    return out


def main():
    idxs = [int(a) for a in sys.argv[1:]] or [6, 8, 20, 25, 26, 27, 33, 40]
    frames = m.load_frames(0.048)
    params = m.FitParams()
    roi = 0.75 * max(m.SIZE) + params.roi_margin_m
    for f in frames:
        if f["idx"] not in idxs:
            continue
        prior = m.make_prior(f["odom_map"], (4.10, 1.90, 0.15))
        cropped = m.crop_height_and_roi(f["pts"], z_min=m.Z_MIN, z_max=m.Z_MAX,
                                        center_xy=(prior.rough_x, prior.rough_y),
                                        roi_radius=roi)
        support = cropped[cropped[:, 2] < m.SURFACE_Z - 0.005]
        if support.shape[0] < 10:
            print("idx %3d 支撑点不足" % f["idx"])
            continue
        xy = support[:, :2]
        yaw, sharp, margin = m.estimate_yaw(xy, prior.rough_yaw)
        c, s = math.cos(yaw), math.sin(yaw)
        u = xy @ np.array([c, s])
        v = xy @ np.array([-s, c])
        cam = np.asarray(f["sensor"], dtype=float)
        print("idx %3d  n_sup=%4d yaw=%+.3f margin=%.2f  cam_u=%+.3f cam_v=%+.3f"
              % (f["idx"], support.shape[0], yaw, margin,
                 float(cam @ np.array([c, s])), float(cam @ np.array([-s, c]))))
        for name, proj in (("u", u), ("v", v)):
            for med, nn, nw, ratio, zspan in peaks_of(proj, support[:, 2]):
                print("   %s 峰 @%+7.3f  narrow=%3d wide=%3d sharp=%.2f zspan=%.3f"
                      % (name, med, nn, nw, ratio, zspan))


if __name__ == "__main__":
    main()
