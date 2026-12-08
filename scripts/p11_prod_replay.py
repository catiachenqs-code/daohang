#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""#11 第二段：用**生产代码路径**（fitting.fit_target + support）在 103 帧真实点云上回放。

与 scripts/flat_a_datadriven_p11.py（离线原型）互为对照：本脚本调用的是
``ranger_mini_v3_targetperception.fitting`` 里已落地的支撑反推实现，
验证"离线原型 → 正式源码"移植无偏差，并复现 tracker 锁定误差门禁。

用法：python3 scripts/p11_prod_replay.py [--dt 0.048]
"""
import argparse
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

import flat_a_datadriven_p11 as proto  # noqa: E402  只用它的帧加载与先验构造
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    FitParams, SupportPriorSpec, fit_target, support_speed_ok)
from ranger_mini_v3_targetperception.tracker import (  # noqa: E402
    OdomTargetTracker, TrackerParams)

SUPPORT = SupportPriorSpec(outer_half_x=0.36, outer_half_y=0.36,
                           inner_half_x=0.16, inner_half_y=0.16)


def run(frames, rough_map, label, params, tracker_params):
    tracker = OdomTargetTracker(tracker_params)
    errs = []
    lock_idx = None
    lock_err = None
    final = None
    for f in frames:
        prior = proto.make_prior(f["odom_map"], rough_map)
        if not support_speed_ok(f["v"], f["w"], params):
            tracker.update_odom(f["stamp"], (f["cam"][0], f["cam"][1], f["cam"][2]))
            continue
        fit = fit_target(f["pts"], prior, params, sensor_xy=f["sensor"],
                         support=SUPPORT)
        tracker.update_odom(f["stamp"], (f["cam"][0], f["cam"][1], f["cam"][2]))
        if not fit.ok:
            continue
        errs.append(float(np.linalg.norm(np.array([fit.x, fit.y]) - proto.TRUTH)))
        was_locked = tracker.locked
        tracker.update_perception(f["stamp"], fit)
        if tracker.locked and not was_locked and lock_idx is None:
            lock_idx = f["idx"]
            lock_err = float(np.linalg.norm(
                np.array(tracker.target_in_odom[:2]) - proto.TRUTH))
    if tracker.target_in_odom is not None:
        final = float(np.linalg.norm(
            np.array(tracker.target_in_odom[:2]) - proto.TRUTH))
    errs = np.array(errs) if errs else np.array([np.nan])
    return dict(label=label, n=int(errs.size), mean=float(np.nanmean(errs)),
                p95=float(np.nanpercentile(errs, 95)), lock_idx=lock_idx,
                lock_err=lock_err, final=final)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dt", type=float, default=0.048)
    args = ap.parse_args()
    frames = proto.load_frames(args.dt)
    params = FitParams()
    tp = TrackerParams(lock_hold_gate_m=0.05)
    groups = [
        ("组 1 正常先验 (4.10,1.90,0.15)", (4.10, 1.90, 0.15)),
        ("组 2 M2-4 +0.30 m x / +15°", (4.40, 1.90, 0.15 + math.radians(15.0))),
        ("组 2b M2-4 +0.30 m y / +15°", (4.10, 2.20, 0.15 + math.radians(15.0))),
        ("组 3 压力 +0.60 m x / +30°", (4.70, 1.90, 0.15 + math.radians(30.0))),
        ("组 3b 压力 -0.60 m y / -30°", (4.10, 1.30, 0.15 - math.radians(30.0))),
    ]
    print("生产路径回放：frames=%d dt=%.3f" % (len(frames), args.dt))
    print("%-34s %-8s %-8s %-8s %-10s %-10s %-8s"
          % ("先验组", "可反推", "mean", "p95", "首锁idx", "锁定瞬间", "末帧"))
    for label, rough in groups:
        r = run(frames, rough, label, params, tp)
        print("%-34s %-8d %-8.3f %-8.3f %-10s %-10s %-8s"
              % (r["label"], r["n"], r["mean"], r["p95"],
                 "-" if r["lock_idx"] is None else r["lock_idx"],
                 "饿死" if r["lock_err"] is None else "%.3f" % r["lock_err"],
                 "-" if r["final"] is None else "%.3f" % r["final"]))
    return 0


if __name__ == "__main__":
    sys.exit(main())
