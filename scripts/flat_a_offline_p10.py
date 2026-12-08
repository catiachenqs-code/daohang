#!/usr/bin/env python3
"""派工单 #10 第 1 项：dt 补偿后的"支撑竖直面反推中心"离线复测（103 帧，H_const 口径）。

反推原理（方案 A 的核心几何，与真值口径无关）：
  支撑结构（角墩）与目标刚性固连，任务侧声明"支撑外廓相对目标中心的偏移"后，
  观测到的竖直面位置即可反推目标中心：
      center_u = obs(u = -a_out) + a_out ； center_u = obs(u = +a_in) - a_in
  本脚本用 M2-1 的真实角墩几何（外侧面 ±0.36、内侧面 ±0.16）做精度验证。

与 scripts/flat_block_derived_center.py 的差别：
  1. 加入 TF 时间戳补偿 dt（录制 TF 为最新，点云早 dt）：M_corr = D·M_rec，
     D 为绕 z 转 Δyaw 的平面刚体变换（相机相对底盘姿态固定，严格成立）；
  2. 真值统一用 H_const（点云坐标系里网片恒在 (4.00,1.85)）；
  3. 统计静止帧/运动帧的反推中心误差（mean/p50/p95/max）与抖动幅度；
  4. 把反推中心当作观测喂进现有 tracker（gate_N2 + require_full_frame_for_lock），
     给出首次锁定帧号与最终锁定误差；
  5. 额外测试"仅低速帧参与反推锁定"能否压平运动帧抖动。

用法：python3 scripts/flat_a_offline_p10.py [--dt 0.0 0.048 0.090]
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

from ranger_mini_v3_targetperception.cloud_ops import crop_height_and_roi  # noqa: E402
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, FitResult, TargetPriorSpec, TYPE_FLAT)
from ranger_mini_v3_targetperception.se2 import (  # noqa: E402
    compose_se2, quat_to_yaw, transform_points_3d, transform_to_matrix44)
from ranger_mini_v3_targetperception.tracker import (  # noqa: E402
    OdomTargetTracker, TrackerParams)

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
PRIOR_MAP = (4.10, 1.90, 0.15)
TRUTH = np.array([4.00, 1.85])
BASE_H = 0.31
SURFACE_Z = 0.52          # 先验 size_z：目标表面层下边界 = size_z - 0.005
# 支撑外廓声明（方案 A 的任务侧配置，M2-1 角墩）：外侧面 ±0.36、内侧面 ±0.16
PLANES = {"u_out-": ("u", -0.36, +0.36), "u_in+": ("u", 0.16, -0.16),
          "v_in-": ("v", -0.16, +0.16), "v_out+": ("v", 0.16, -0.16)}
TOL = 0.08
MIN_PLANE_PTS = 8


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
    for k, r in enumerate(recs):
        t_q = r["stamp"] - float(dt_shift)
        cx = float(np.interp(t_q, stamps, xs))
        cy = float(np.interp(t_q, stamps, ys))
        cyaw = float(np.interp(t_q, stamps, yaws))
        yaw_rec = quat_to_yaw(float(r["tf_cam"][3]), float(r["tf_cam"][4]),
                              float(r["tf_cam"][5]), float(r["tf_cam"][6]))

        pts_odom = transform_points_3d(r["pts"], _tf_mat(r["tf_cam"]))
        if abs(float(r["tf_base"][2])) < 0.05:
            pts_odom = pts_odom.copy()
            pts_odom[:, 2] += BASE_H
        dyaw = cyaw - yaw_rec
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
                                rough_yaw=prior_odom[2], size_x=SIZE[0], size_y=SIZE[1],
                                size_z=SURFACE_Z, z_min=Z_MIN, z_max=Z_MAX)
        out.append(dict(idx=r["idx"], pts=pts_odom, prior=prior, sensor=(cx, cy),
                        stamp=r["stamp"], cam=(cx, cy, cyaw), dyaw=dyaw))

    # 相机速度（相邻帧差分；相机与底盘刚性固连，速度即底盘速度）
    for k, f in enumerate(out):
        if k == 0 or k == len(out) - 1:
            f["v"], f["w"] = 0.0, 0.0
            continue
        dt = out[k + 1]["stamp"] - out[k - 1]["stamp"]
        if dt <= 1e-6:
            f["v"], f["w"] = 0.0, 0.0
            continue
        v = math.hypot(out[k + 1]["cam"][0] - out[k - 1]["cam"][0],
                       out[k + 1]["cam"][1] - out[k - 1]["cam"][1]) / dt
        w = abs(out[k + 1]["cam"][2] - out[k - 1]["cam"][2]) / dt
        f["v"], f["w"] = v, w
    return out


def derived_center(cropped, yaw=0.0):
    """由支撑竖直面反推目标中心；点数不足返回 None。

    ``yaw`` 为投影所用目标朝向：真实实现里只能来自先验 rough_yaw 或竖直面自身的主方向，
    这里做成参数以量化"朝向先验有偏差时反推还准不准"。
    """
    vert = cropped[cropped[:, 2] < SURFACE_Z - 0.005]
    if vert.shape[0] < 20:
        return None
    rel = vert[:, :2] - TRUTH
    c, s = math.cos(yaw), math.sin(yaw)
    u = c * rel[:, 0] + s * rel[:, 1]
    v = -s * rel[:, 0] + c * rel[:, 1]
    cu, cv = [], []
    used = []
    for name, (axis, expect, delta) in PLANES.items():
        a = u if axis == "u" else v
        other = v if axis == "u" else u
        m = (np.abs(a - expect) <= TOL) & (np.abs(other) >= 0.10) & (np.abs(other) <= 0.42)
        if int(m.sum()) < MIN_PLANE_PTS:
            continue
        obs = float(np.median(a[m]))
        used.append((name, int(m.sum()), obs))
        (cu if axis == "u" else cv).append(obs + delta)
    if not cu or not cv:
        return None
    return TRUTH + np.array([float(np.median(cu)), float(np.median(cv))]), used


def stats(errs):
    a = np.asarray(errs, dtype=float)
    if a.size == 0:
        return "n=0"
    return ("n=%d mean=%.3f p50=%.3f p95=%.3f max=%.3f"
            % (a.size, a.mean(), np.percentile(a, 50), np.percentile(a, 95), a.max()))


def run(frames, dt, low_speed_only, yaw=0.0):
    params = FitParams()
    roi = 0.75 * max(SIZE) + params.roi_margin_m
    tracker = OdomTargetTracker(TrackerParams())
    rows = []
    lock = None
    final = None
    for f in frames:
        cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                      center_xy=(f["prior"].rough_x, f["prior"].rough_y),
                                      roi_radius=roi)
        dc = derived_center(cropped, yaw=yaw) if cropped.shape[0] >= 30 else None
        slow = (f["v"] < 0.05 and f["w"] < 0.10)
        usable = dc is not None and (slow or not low_speed_only)
        if dc is not None:
            center, used = dc
            err = float(np.linalg.norm(center - TRUTH))
            rows.append(dict(idx=f["idx"], err=err, ex=center[0] - TRUTH[0],
                             ey=center[1] - TRUTH[1], v=f["v"], w=f["w"],
                             static=(f["v"] < 0.02 and f["w"] < 0.05), used=used))
        else:
            rows.append(dict(idx=f["idx"], err=None, v=f["v"], w=f["w"],
                             static=(f["v"] < 0.02 and f["w"] < 0.05), used=[]))
        if usable:
            fit = FitResult(ok=True, x=float(center[0]), y=float(center[1]), yaw=0.0,
                            confidence=0.8, span_x=SIZE[0], span_y=SIZE[1],
                            n_inliers=40, var_xy=params.base_sigma_xy_m ** 2,
                            var_yaw=params.base_sigma_yaw_rad ** 2, partial=False,
                            reason="ok")
        else:
            fit = FitResult(ok=False, reason="no_support_face")
        tracker.update_perception(float(f["idx"]), fit)
        if tracker.locked and lock is None:
            t = tracker.target_in_odom
            lock = (f["idx"], math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1]))
        if tracker.locked:
            t = tracker.target_in_odom
            final = math.hypot(t[0] - TRUTH[0], t[1] - TRUTH[1])

    ok_rows = [r for r in rows if r["err"] is not None]
    stat = [r for r in ok_rows if r["static"]]
    mov = [r for r in ok_rows if not r["static"]]
    print("=== dt=%.3f low_speed_only=%s yaw=%.3f rad" % (dt, low_speed_only, yaw))
    print("    可反推帧 %d/%d（静止 %d / 运动 %d）"
          % (len(ok_rows), len(rows), len(stat), len(mov)))
    print("    全部  err: %s" % stats([r["err"] for r in ok_rows]))
    print("    静止  err: %s" % stats([r["err"] for r in stat]))
    print("    运动  err: %s" % stats([r["err"] for r in mov]))
    if ok_rows:
        ex = np.array([r["ex"] for r in ok_rows])
        ey = np.array([r["ey"] for r in ok_rows])
        print("    抖动（误差分量 std / 峰峰值）: u %.3f/%.3f  v %.3f/%.3f"
              % (ex.std(), np.ptp(ex), ey.std(), np.ptp(ey)))
        if mov:
            exm = np.array([r["ex"] for r in mov])
            eym = np.array([r["ey"] for r in mov])
            print("    运动帧抖动: u std=%.3f ptp=%.3f | v std=%.3f ptp=%.3f"
                  % (exm.std(), np.ptp(exm), eym.std(), np.ptp(eym)))
    if lock:
        print("    tracker 首锁 idx=%d err=%.3f | 末帧锁点 err=%.3f"
              % (lock[0], lock[1], final))
    else:
        print("    tracker 未锁定（饿死）")
    return dict(dt=dt, low=low_speed_only, n=len(ok_rows), yaw=yaw,
                mean=float(np.mean([r["err"] for r in ok_rows])) if ok_rows else None,
                p95=float(np.percentile([r["err"] for r in ok_rows], 95)) if ok_rows else None,
                lock_idx=lock[0] if lock else None,
                lock_err=lock[1] if lock else None, final=final)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", nargs="*", type=float, default=[0.0, 0.048, 0.090])
    ap.add_argument("--yaw", nargs="*", type=float, default=None,
                    help="投影朝向（rad）；缺省只跑 0.0（真值朝向）")
    ap.add_argument("--dump", action="store_true", help="打印逐帧明细")
    args = ap.parse_args()
    summary = []
    if args.yaw:
        frames = load_frames(args.dt[0] if args.dt else 0.048)
        dt = args.dt[0] if args.dt else 0.048
        print("############ 朝向敏感性（dt=%.3f，仅低速帧）" % dt)
        for yaw in args.yaw:
            summary.append(run(frames, dt, True, yaw=yaw))
        print("=== 朝向敏感性汇总")
        print("%-8s %-8s %-10s %-10s %-10s %-10s"
              % ("yaw", "可反推帧", "mean", "p95", "首锁idx", "锁误差"))
        for r in summary:
            print("%-8.3f %-8d %-10s %-10s %-10s %-10s"
                  % (r["yaw"], r["n"],
                     "-" if r["mean"] is None else "%.3f" % r["mean"],
                     "-" if r["p95"] is None else "%.3f" % r["p95"],
                     "-" if r["lock_idx"] is None else r["lock_idx"],
                     "饿死" if r["lock_err"] is None else "%.3f" % r["lock_err"]))
        return 0
    for dt in args.dt:
        frames = load_frames(dt)
        if args.dump:
            params = FitParams()
            roi = 0.75 * max(SIZE) + params.roi_margin_m
            print("############ dt=%.3f 逐帧明细" % dt)
            print("%-5s %-7s %-7s %-16s %-8s %-6s %s"
                  % ("idx", "|v|", "|w|", "反推中心偏移(u,v)", "err", "静止", "用到的面"))
            for f in frames:
                cropped = crop_height_and_roi(f["pts"], z_min=Z_MIN, z_max=Z_MAX,
                                              center_xy=(f["prior"].rough_x, f["prior"].rough_y),
                                              roi_radius=roi)
                dc = derived_center(cropped) if cropped.shape[0] >= 30 else None
                if dc is None:
                    continue
                center, used = dc
                print("%-5d %-7.3f %-7.3f (%+.3f,%+.3f)   %.3f  %-6s %s"
                      % (f["idx"], f["v"], f["w"], center[0] - TRUTH[0],
                         center[1] - TRUTH[1],
                         float(np.linalg.norm(center - TRUTH)),
                         "是" if (f["v"] < 0.02 and f["w"] < 0.05) else "否",
                         " ".join("%s(n=%d)" % (n, c) for n, c, _ in used)))
        for low in (False, True):
            summary.append(run(frames, dt, low))
    print("=== 汇总（决策门：tracker 锁定误差 ≤ 0.05 且无饿死）")
    print("%-8s %-10s %-8s %-10s %-10s %-10s %-10s"
          % ("dt", "低速帧", "可反推帧", "mean", "p95", "首锁idx", "锁误差"))
    for r in summary:
        print("%-8.3f %-10s %-8d %-10s %-10s %-10s %-10s"
              % (r["dt"], "仅" if r["low"] else "全部", r["n"],
                 "-" if r["mean"] is None else "%.3f" % r["mean"],
                 "-" if r["p95"] is None else "%.3f" % r["p95"],
                 "-" if r["lock_idx"] is None else r["lock_idx"],
                 "饿死" if r["lock_err"] is None else "%.3f" % r["lock_err"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
