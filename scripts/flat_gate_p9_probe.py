#!/usr/bin/env python3
"""派工单 #9 第 3 项补充探针：表面层高度门为什么会饿死完整 `_fit_flat` 链路。

事实（scripts/flat_gate_p9.py）：高度门开启后 ok 帧从 13 掉到 0~1，tracker 饿死。
原因是门剔掉角墩点后，两轴跨度同时跌破 partial_span_ratio*size（0.51 m），
被"两轴同时残缺过多"直接否掉；而 #8-1 报告的 25/58 好帧是**裸分位中点**估计，
没有过 `_fit_flat` 的尺寸/可见性校验，两者不是同一口径。

本脚本逐帧打印：门内点数、两轴跨度、裸中点误差、以及在几档
partial_span_ratio / min_visible_ratio 下 tracker 的首锁帧与锁定误差，
用于判断"门 + 放宽可见性门限"是否值得继续（仍属离线，不进 Gazebo）。
用法：python3 scripts/flat_gate_p9_probe.py [--dt 0.048]
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

from flat_gate_p9 import TRUTH, load_frames  # noqa: E402
from ranger_mini_v3_targetperception.cloud_ops import (  # noqa: E402
    crop_height_and_roi, denoise_xy)
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, fit_target)
from ranger_mini_v3_targetperception.tracker import (  # noqa: E402
    OdomTargetTracker, TrackerParams)


def gated_stats(f, params):
    prior = f["prior"]
    roi = 0.75 * max(prior.size_x, prior.size_y) + params.roi_margin_m
    cropped = crop_height_and_roi(f["pts"], z_min=prior.z_min, z_max=prior.z_max,
                                  center_xy=(prior.rough_x, prior.rough_y),
                                  roi_radius=roi)
    if cropped.shape[0] == 0:
        return None
    z = cropped[:, 2]
    m = (z >= prior.size_z - params.flat_surface_layer_below_m) & \
        (z <= prior.size_z + params.flat_surface_layer_above_m)
    pts = cropped[m]
    if pts.shape[0] < 3:
        return dict(n_raw=cropped.shape[0], n_gate=int(pts.shape[0]),
                    span=(0.0, 0.0), err=None)
    rel = pts[:, :2] - np.array(TRUTH[:2])
    u, v = rel[:, 0], rel[:, 1]
    lo_u, hi_u = float(np.percentile(u, 1)), float(np.percentile(u, 99))
    lo_v, hi_v = float(np.percentile(v, 1)), float(np.percentile(v, 99))
    mid = (0.5 * (lo_u + hi_u), 0.5 * (lo_v + hi_v))
    return dict(n_raw=cropped.shape[0], n_gate=int(pts.shape[0]),
                span=(hi_u - lo_u, hi_v - lo_v),
                err=math.hypot(mid[0], mid[1]))


def simulate(frames, params, label, tracker_params=None):
    tracker = OdomTargetTracker(tracker_params or TrackerParams())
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
    print("--- %s" % label)
    print("    ok=%d 完整=%d | 完整帧 err mean=%s | ≤0.05=%d"
          % (len(ok), len(full),
             "%.3f" % np.mean([x[3] for x in full]) if full else "-",
             sum(1 for x in full if x[3] <= 0.05)))
    if lock:
        print("    首锁 idx=%d err=%.3f span=(%.2f,%.2f) | 末帧 %.3f"
              % (lock[0], lock[1], lock[2][1], lock[2][2], final))
    else:
        print("    未锁定（饿死）")
    reasons = {}
    for x in rows:
        if not x[1]:
            key = x[6].split(":")[0]
            reasons[key] = reasons.get(key, 0) + 1
    print("    失败原因分布: %s" % reasons)
    return lock


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", type=float, default=0.048)
    args = ap.parse_args()
    frames = load_frames(args.dt)
    base = FitParams()

    print("############ 逐帧门内统计（dt=%.3f）" % args.dt)
    print("%-5s %-7s %-7s %-16s %-8s" % ("idx", "n_raw", "n_gate", "span(u,v)", "中点err"))
    for f in frames:
        s = gated_stats(f, base)
        if s is None:
            continue
        print("%-5d %-7d %-7d (%5.3f,%5.3f)   %s"
              % (f["idx"], s["n_raw"], s["n_gate"], s["span"][0], s["span"][1],
                 "-" if s["err"] is None else "%.3f" % s["err"]))

    print("############ 门限组合扫描（高度门=开，require_full_frame_for_lock=True）")
    for psr in (0.88, 0.75, 0.65, 0.55):
        for mvr in (0.40, 0.25):
            p = FitParams(partial_span_ratio=psr, min_visible_ratio=mvr)
            simulate(frames, p, "partial_span_ratio=%.2f min_visible_ratio=%.2f"
                     % (psr, mvr))

    print("############ 放开完整帧要求（require_full_frame_for_lock=False，高度门=开）")
    for psr in (0.88, 0.75, 0.65):
        for mvr in (0.40, 0.25):
            p = FitParams(partial_span_ratio=psr, min_visible_ratio=mvr)
            simulate(frames, p, "psr=%.2f mvr=%.2f" % (psr, mvr),
                     TrackerParams(require_full_frame_for_lock=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
