#!/usr/bin/env python3
"""派工单 #4 第 3 项：锁定质量门离线验证（只读 103 帧，不改源码）。

对比三种锁定策略，全部在 OdomTargetTracker 外部用脚本模拟：
  base     现状：lock_confirm_frames=2，连续两帧 ok 即锁（不比较两帧是否一致）
  gate_N2  滑动窗内连续 2 个有效拟合帧一致（位置互差 <0.05 m、|Δyaw|<0.10 rad）才锁
  gate_N3  同上，需要 3 帧

"连续有效帧"指跳过被拒收的帧后，最近的 N 个 ok 帧两两互差都在门限内。
输出：首次锁定帧号、锁定时刻误差、被锁帧来源（single/accum 由 reason 推断）、
以及从未锁定的风险。
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                "ranger_mini_v3_targetperception"))
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, TargetPriorSpec, TYPE_FLAT, fit_target)
from ranger_mini_v3_targetperception.se2 import (  # noqa: E402
    transform_to_matrix44, transform_points_3d, compose_se2, quat_to_yaw, angle_diff)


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


def load_frames(cloud_dir, truth, prior_map, size, z_min, z_max, base_h):
    files = sorted(glob.glob(os.path.join(cloud_dir, "frame_*.npz")))
    odom_map = None
    out = []
    for i, path in enumerate(files):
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
            pts_odom[:, 2] += base_h
        odom_map = invert_se2_pose(tf_to_se2(tf_map_odom))
        prior_odom = compose_se2(odom_map, prior_map)
        truth_odom = compose_se2(odom_map, truth)
        sensor_xy = (float(tf_odom_cam[0]), float(tf_odom_cam[1]))
        prior = TargetPriorSpec(target_type=TYPE_FLAT,
                                rough_x=prior_odom[0], rough_y=prior_odom[1],
                                rough_yaw=prior_odom[2],
                                size_x=size[0], size_y=size[1],
                                size_z=0.52, z_min=z_min, z_max=z_max)
        out.append(dict(idx=i, name=os.path.basename(path), pts=pts_odom, prior=prior,
                        sensor=sensor_xy, truth=truth_odom,
                        cam_d=math.hypot(sensor_xy[0] - truth_odom[0],
                                         sensor_xy[1] - truth_odom[1])))
    return out


def eval_frame(f, params):
    r = fit_target(f["pts"], f["prior"], params, sensor_xy=f["sensor"])
    if r.ok:
        err = math.hypot(r.x - f["truth"][0], r.y - f["truth"][1])
        dyaw = abs(angle_diff(r.yaw, f["truth"][2]))
    else:
        err = dyaw = None
    return r, err, dyaw


def simulate(frames, mode, n_req=2, pos_tol=0.05, yaw_tol=0.10):
    """返回 (lock_idx, lock_err, lock_dyaw, lock_frame_names, lock_pose)。"""
    ok_buf = []          # 最近 ok 的 (idx, x, y, yaw, err, dyaw, reason)
    for f in frames:
        r, err, dyaw = eval_frame(f, FitParams())
        if not r.ok:
            continue
        ok_buf.append(dict(idx=f["idx"], x=r.x, y=r.y, yaw=r.yaw, err=err,
                           dyaw=dyaw, reason=r.reason,
                           span=(r.span_x, r.span_y), partial=r.partial))
        if len(ok_buf) > n_req:
            ok_buf.pop(0)
        if len(ok_buf) < n_req:
            continue
        if mode == "base":
            consistent = True
        else:
            consistent = True
            for a in ok_buf:
                for b in ok_buf:
                    if (math.hypot(a["x"] - b["x"], a["y"] - b["y"]) > pos_tol
                            or abs(angle_diff(a["yaw"], b["yaw"])) > yaw_tol):
                        consistent = False
        if consistent:
            m = ok_buf[-1]
            return (m["idx"], m["err"], m["dyaw"], [o["idx"] for o in ok_buf],
                    (m["x"], m["y"], m["yaw"]), m)
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True)
    ap.add_argument("--truth", nargs=3, type=float, default=[4.00, 1.85, 0.00])
    ap.add_argument("--prior", nargs=3, type=float, default=[4.10, 1.90, 0.15])
    ap.add_argument("--size", nargs=2, type=float, default=[0.58, 0.58])
    ap.add_argument("--z-min", type=float, default=0.45)
    ap.add_argument("--z-max", type=float, default=0.60)
    ap.add_argument("--base-height", type=float, default=0.31)
    ap.add_argument("--pos-tol", type=float, default=0.05)
    ap.add_argument("--yaw-tol", type=float, default=0.10)
    args = ap.parse_args()

    frames = load_frames(args.dir, tuple(args.truth), tuple(args.prior),
                         args.size, args.z_min, args.z_max, args.base_height)
    print("frames loaded:", len(frames))
    print("%-8s %-9s %-9s %-10s %-14s %s" % (
        "mode", "lock_idx", "lock_err", "lock_dyaw", "ok_frames_used", "lock_reason/span"))
    for mode, n in (("base", 2), ("gate_N2", 2), ("gate_N3", 3)):
        res = simulate(frames, mode, n, args.pos_tol, args.yaw_tol)
        if res is None:
            print("%-8s never locked" % mode)
            continue
        idx, err, dyaw, used, pose, m = res
        print("%-8s %-9d %-9.3f %-10.3f %-14s %s span=%s" % (
            mode, idx, err, dyaw, used, m["reason"],
            "(%.2f,%.2f)" % m["span"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
