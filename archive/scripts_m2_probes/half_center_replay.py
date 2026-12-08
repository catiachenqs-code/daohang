#!/usr/bin/env python3
"""方案 B（半中心外推方向硬判据）的离线回放验证。

对 ``wsl_cloud_capture.py`` 落盘的真实帧逐帧跑 ``fit_target``，对比：

  A_old  half_center_sensor_rule=False          旧优先级（前景 > 传感器 > 先验）
  B_new  sensor_rule=True, conflict_reject=True 视线判据优先 + 证据冲突拒收
  B_norej sensor_rule=True, conflict_reject=False 只改方向不拒收

输出：
  * 每组的 accept 率、|err| 的 mean/p50/p95/max、>0.20 m 的帧数（即"近侧误外推"坏帧）；
  * 最长连续拒收帧数（判断会不会把跟踪器饿死）；
  * 逐帧明细（可选 --dump）。

用法：
  python3 half_center_replay.py --dir AIMemory/m2_runs/m2_1_diag_p1/cloud \
      --truth 4.00 1.85 0.00 --prior 4.10 1.90 0.15
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, TargetPriorSpec, TYPE_FLAT, fit_target)
from ranger_mini_v3_targetperception.se2 import (  # noqa: E402
    transform_to_matrix44, transform_points_3d, compose_se2, quat_to_yaw)


def tf_to_mat(tf7):
    x, y, z, qx, qy, qz, qw = [float(v) for v in tf7]
    return transform_to_matrix44(x, y, z, qx, qy, qz, qw)


def tf_to_se2(tf7):
    return (float(tf7[0]), float(tf7[1]),
            quat_to_yaw(tf7[3], tf7[4], tf7[5], tf7[6]))


def invert_se2_pose(p):
    x, y, yaw = p
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, -yaw)


def longest_false_run(flags):
    best = cur = 0
    for f in flags:
        cur = cur + 1 if not f else 0
        best = max(best, cur)
    return best


def stats(errs):
    if not errs:
        return dict(n=0, mean=None, p50=None, p95=None, max=None, bad20=0)
    a = np.asarray(errs, dtype=float)
    return dict(n=a.size, mean=float(np.mean(a)), p50=float(np.percentile(a, 50)),
                p95=float(np.percentile(a, 95)), max=float(np.max(a)),
                bad20=int(np.sum(a > 0.20)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--truth", nargs=3, type=float, default=[4.00, 1.85, 0.00])
    ap.add_argument("--prior", nargs=3, type=float, default=[4.10, 1.90, 0.15])
    ap.add_argument("--size", nargs=2, type=float, default=[0.58, 0.58])
    ap.add_argument("--z-min", type=float, default=0.45)
    ap.add_argument("--z-max", type=float, default=0.60)
    ap.add_argument("--base-height", type=float, default=0.31)
    ap.add_argument("--max-frames", type=int, default=400)
    ap.add_argument("--dump", default="")
    args = ap.parse_args()

    files = sorted(glob.glob(os.path.join(args.dir, "frame_*.npz")))[:args.max_frames]
    if not files:
        print("no frames in", args.dir)
        return 2

    roi_radius = 0.75 * max(args.size) + FitParams().roi_margin_m
    tx, ty, tyaw = args.truth

    variants = {
        "A_old": FitParams(half_center_sensor_rule=False,
                           half_center_conflict_reject=False),
        "B_new": FitParams(half_center_sensor_rule=True,
                           half_center_conflict_reject=True),
        "B_norej": FitParams(half_center_sensor_rule=True,
                             half_center_conflict_reject=False),
    }
    acc = {k: dict(ok=[], err=[], outs=[]) for k in variants}

    for path in files:
        d = np.load(path, allow_pickle=False)
        pts = np.asarray(d["pts"], dtype=float)
        if pts.shape[0] == 0:
            continue
        tf_map_odom = d["tf_map_odom"]
        tf_odom_cam = d["tf_odom_cam"]
        tf_odom_base = d["tf_odom_base"]
        if not (np.all(np.isfinite(tf_odom_cam)) and np.all(np.isfinite(tf_map_odom))):
            continue

        pts_odom = transform_points_3d(pts, tf_to_mat(tf_odom_cam))
        if abs(float(tf_odom_base[2])) < 0.05:
            pts_odom = pts_odom.copy()
            pts_odom[:, 2] += args.base_height

        odom_map = invert_se2_pose(tf_to_se2(tf_map_odom))
        prior_odom = compose_se2(odom_map, tuple(args.prior))
        truth_odom = compose_se2(odom_map, (tx, ty, tyaw))
        sensor_xy = (float(tf_odom_cam[0]), float(tf_odom_cam[1]))
        prior = TargetPriorSpec(target_type=TYPE_FLAT,
                                rough_x=prior_odom[0], rough_y=prior_odom[1],
                                rough_yaw=prior_odom[2],
                                size_x=args.size[0], size_y=args.size[1],
                                size_z=0.52, z_min=args.z_min, z_max=args.z_max)

        for name, p in variants.items():
            r = fit_target(pts_odom, prior, p, sensor_xy=sensor_xy)
            acc[name]["ok"].append(bool(r.ok))
            if r.ok:
                acc[name]["err"].append(
                    math.hypot(r.x - truth_odom[0], r.y - truth_odom[1]))
            acc[name]["outs"].append(
                (os.path.basename(path), bool(r.ok),
                 None if not r.ok else math.hypot(r.x - truth_odom[0],
                                                  r.y - truth_odom[1]),
                 r.reason))

    print("frames used:", len(acc["A_old"]["ok"]), "roi_r=%.3f" % roi_radius)
    for name in ("A_old", "B_new", "B_norej"):
        st = stats(acc[name]["err"])
        n_ok = int(np.sum(acc[name]["ok"]))
        n = len(acc[name]["ok"])
        print("\n[%s] accept %d/%d = %.3f | 最长连续拒收 %d 帧"
              % (name, n_ok, n, n_ok / max(1, n),
                 longest_false_run(acc[name]["ok"])))
        if st["n"]:
            print("    err mean %.3f | p50 %.3f | p95 %.3f | max %.3f | >0.20m %d 帧"
                  % (st["mean"], st["p50"], st["p95"], st["max"], st["bad20"]))
        fails = [o for o in acc[name]["outs"] if not o[1]]
        if fails:
            from collections import Counter
            reasons = Counter(o[3].split(":")[0][:24] for o in fails)
            print("    拒收原因:", dict(reasons))

    if args.dump:
        with open(args.dump, "w", encoding="utf-8") as f:
            for i, o in enumerate(acc["B_new"]["outs"]):
                a = acc["A_old"]["outs"][i]
                f.write("%s\tA_old=%s/%.3f\tB_new=%s/%.3f\t%s\n" % (
                    o[0],
                    "ok" if a[1] else "no", -1 if a[2] is None else a[2],
                    "ok" if o[1] else "no", -1 if o[2] is None else o[2],
                    o[3]))
        print("\n逐帧明细 ->", args.dump)
    return 0


if __name__ == "__main__":
    sys.exit(main())
