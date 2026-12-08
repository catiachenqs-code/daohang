#!/usr/bin/env python3
"""派工单 #9 第 3 项：103 帧离线门禁（TF 时间戳对齐 + 表面层高度门 + gate_N2）。

真值口径：H_const —— 点云所在坐标系里网片恒在 (4.00, 1.85, 0)
（scripts/flat_truth_verdict.py 静止帧 26 判决，2 mm 级吻合；旧口径把 map->odom
偏移重复算了一次，偏低 6.4 cm）。

TF 时间戳错位的离线补偿（不依赖真值口径）：
  录制时 TF 用 Time()（最新），点云比它早 dt。设 Q(t) 为录制到的相机位姿序列
  （采样时刻 = stamp_i + dt），则点云真实时刻的位姿 = Q(stamp_i - dt)，
  用相邻帧线性插值得到 (x, y, yaw)；相机相对底盘的姿态固定，故
  M_corr = D · M_rec，D 为绕 z 轴转 Δyaw 的平面刚体变换（严格成立）。
  dt=0 即当前实跑行为；dt 取 0.048（全局最小二乘）~0.09（逐帧中位）做敏感性扫描。

用法：python3 scripts/flat_gate_p9.py [--dt 0.0 0.048 0.09]
"""
import argparse
import glob
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, TargetPriorSpec, TYPE_FLAT, fit_target)
from ranger_mini_v3_targetperception.se2 import (  # noqa: E402
    compose_se2, quat_to_yaw, transform_points_3d, transform_to_matrix44)
from ranger_mini_v3_targetperception.tracker import (  # noqa: E402
    OdomTargetTracker, TrackerParams)

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
PRIOR_MAP = (4.10, 1.90, 0.15)
TRUTH = (4.00, 1.85, 0.0)
BASE_H = 0.31


def _tf_mat(tf7):
    x, y, z, qx, qy, qz, qw = [float(v) for v in tf7]
    return transform_to_matrix44(x, y, z, qx, qy, qz, qw)


def _invert_se2(p):
    x, y, yaw = p
    c, s = math.cos(yaw), math.sin(yaw)
    return (-c * x - s * y, s * x - c * y, -yaw)


def load_frames(dt_shift):
    files = sorted(glob.glob(os.path.join(CLOUD, "frame_*.npz")))
    recs = []
    for i, path in enumerate(files):
        d = np.load(path, allow_pickle=False)
        pts = np.asarray(d["pts"], dtype=float)
        if pts.shape[0] == 0:
            continue
        tf_cam = np.asarray(d["tf_odom_cam"], dtype=float)
        tf_base = np.asarray(d["tf_odom_base"], dtype=float)
        tf_mo = np.asarray(d["tf_map_odom"], dtype=float)
        if not (np.all(np.isfinite(tf_cam)) and np.all(np.isfinite(tf_mo))):
            continue
        recs.append(dict(idx=i, pts=pts, stamp=float(d["stamp"]), tf_cam=tf_cam,
                         tf_base=tf_base, tf_mo=tf_mo))

    stamps = np.array([r["stamp"] for r in recs])
    xs = np.array([float(r["tf_cam"][0]) for r in recs])
    ys = np.array([float(r["tf_cam"][1]) for r in recs])
    yaws = np.unwrap(np.array([
        quat_to_yaw(float(r["tf_cam"][3]), float(r["tf_cam"][4]),
                    float(r["tf_cam"][5]), float(r["tf_cam"][6])) for r in recs]))

    out = []
    for r in recs:
        t_q = r["stamp"] - float(dt_shift)
        cx = float(np.interp(t_q, stamps, xs))
        cy = float(np.interp(t_q, stamps, ys))
        cyaw = float(np.interp(t_q, stamps, yaws))

        pts_odom = transform_points_3d(r["pts"], _tf_mat(r["tf_cam"]))
        if abs(float(r["tf_base"][2])) < 0.05:
            pts_odom = pts_odom.copy()
            pts_odom[:, 2] += BASE_H

        # D = Rz(Δyaw)：p_corr = Rz(Δyaw)(p_rec - t_rec) + t_corr
        dyaw = cyaw - quat_to_yaw(float(r["tf_cam"][3]), float(r["tf_cam"][4]),
                                  float(r["tf_cam"][5]), float(r["tf_cam"][6]))
        c, s = math.cos(dyaw), math.sin(dyaw)
        dx = pts_odom[:, 0] - float(r["tf_cam"][0])
        dy = pts_odom[:, 1] - float(r["tf_cam"][1])
        pts_odom = pts_odom.copy()
        pts_odom[:, 0] = c * dx - s * dy + cx
        pts_odom[:, 1] = s * dx + c * dy + cy

        odom_map = _invert_se2((float(r["tf_mo"][0]), float(r["tf_mo"][1]),
                                quat_to_yaw(float(r["tf_mo"][3]), float(r["tf_mo"][4]),
                                            float(r["tf_mo"][5]), float(r["tf_mo"][6]))))
        prior_odom = compose_se2(odom_map, PRIOR_MAP)
        prior = TargetPriorSpec(target_type=TYPE_FLAT,
                                rough_x=prior_odom[0], rough_y=prior_odom[1],
                                rough_yaw=prior_odom[2],
                                size_x=SIZE[0], size_y=SIZE[1],
                                size_z=0.52, z_min=Z_MIN, z_max=Z_MAX)
        out.append(dict(idx=r["idx"], pts=pts_odom, prior=prior, sensor=(cx, cy),
                        truth=TRUTH, dyaw_corr=dyaw))
    return out


def run(frames, label, gate):
    params = FitParams(flat_surface_layer_enable=gate)
    tracker = OdomTargetTracker(TrackerParams())
    rows = []
    lock = None
    final = None
    for f in frames:
        r = fit_target(f["pts"], f["prior"], params, sensor_xy=f["sensor"])
        err = (math.hypot(r.x - TRUTH[0], r.y - TRUTH[1]) if r.ok else None)
        rows.append((f["idx"], r.ok, r.partial, err, r.span_x, r.span_y, r.reason))
        tracker.update_perception(float(f["idx"]), r)
        if tracker.locked and lock is None:
            t = tracker.target_in_odom
            lock = (f["idx"], math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1]),
                    tracker.lock_frame_info)
        if tracker.locked:
            t = tracker.target_in_odom
            final = math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1])

    ok = [x for x in rows if x[1]]
    full = [x for x in ok if not x[2]]
    part = [x for x in ok if x[2]]
    ef = np.array([x[3] for x in full]) if full else np.array([np.nan])
    ep = np.array([x[3] for x in part]) if part else np.array([np.nan])
    n_le = int(np.sum(ef <= 0.05)) if full else 0
    print("=== %s" % label)
    print("    ok=%d (完整=%d, partial=%d) | 饿死=%s"
          % (len(ok), len(full), len(part), "是" if not ok else "否"))
    print("    完整帧 err mean=%.3f max=%.3f | ≤0.05 占比 %d/%d | partial err mean=%.3f max=%.3f"
          % (np.nanmean(ef), np.nanmax(ef), n_le, len(full),
             np.nanmean(ep), np.nanmax(ep)))
    print("    完整帧明细: " + " ".join("%d:%.3f" % (x[0], x[3]) for x in full))
    if lock:
        print("    tracker 首锁 idx=%d err=%.3f 被锁帧(partial,span)=(%.2f,%.2f) | 末帧锁点 err=%.3f"
              % (lock[0], lock[1], lock[2][0], lock[2][1], final))
    else:
        print("    tracker 未锁定（饿死）")
    return dict(full_mean=float(np.nanmean(ef)), full_le=n_le, full_n=len(full),
                lock_idx=lock[0] if lock else None,
                lock_err=lock[1] if lock else None, final=final)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", nargs="*", type=float, default=[0.0, 0.048, 0.09])
    args = ap.parse_args()
    summary = []
    for dt in args.dt:
        frames = load_frames(dt)
        print("############ dt=%.3f s（frames=%d）" % (dt, len(frames)))
        for gate in (False, True):
            res = run(frames, "dt=%.3f 表面层高度门=%s" % (dt, "开" if gate else "关"), gate)
            res["dt"] = dt
            res["gate"] = gate
            summary.append(res)
    print("=== 汇总（决策门：tracker 锁定误差 ≤ 0.06 且无饿死）")
    print("%-8s %-6s %-12s %-12s %-10s %-10s" % (
        "dt", "gate", "完整帧均值", "≤0.05占比", "首锁idx", "锁误差"))
    for r in summary:
        print("%-8.3f %-6s %-12.3f %-12s %-10s %-10s" % (
            r["dt"], "开" if r["gate"] else "关", r["full_mean"],
            "%d/%d" % (r["full_le"], r["full_n"]),
            "-" if r["lock_idx"] is None else r["lock_idx"],
            "饿死" if r["lock_err"] is None else "%.3f" % r["lock_err"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
