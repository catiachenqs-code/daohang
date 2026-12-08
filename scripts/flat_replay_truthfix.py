#!/usr/bin/env python3
"""派工单 #8 第 1 项（修正）：用修正后的真值重算 103 帧离线结论。

背景：scripts/lock_quality_gate_replay.py 的 load_frames 把 truth 写成
    truth_odom = T_odom_map ∘ (4.00,1.85,0)
但角墩竖直面残差与 tf_map_odom.x 的相关系数高达 0.955，且"真值恒定"假设的残差
RMS 更小（0.038 vs 0.055），说明点云所在坐标系里网片就在 (4.00,1.85)，
map 帧相对它另有偏移（tf_map_odom 最大 0.075 m）。因此旧口径的
"完整帧自身偏差 0.061~0.120 m" 含有回放坐标系误差。

本脚本在同一批点云、同一先验（保持与实跑一致的 prior_in_odom）下，
把真值改为恒定 (4.00,1.85,0)，重算：
  - 完整帧/partial 帧位置误差
  - tracker（gate_N2 + require_full_frame_for_lock）锁定帧与锁定误差
并与旧口径并列对照。
用法：python3 scripts/flat_replay_truthfix.py
"""
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))

import lock_quality_gate_replay as L  # noqa: E402
from ranger_mini_v3_targetperception.fitting import FitParams  # noqa: E402
from ranger_mini_v3_targetperception.tracker import OdomTargetTracker, TrackerParams  # noqa: E402

CLOUD = os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud")
SIZE = (0.58, 0.58)
Z_MIN, Z_MAX = 0.45, 0.60
TRUTH_CONST = (4.00, 1.85, 0.0)


def run(frames, label):
    params = FitParams()
    tracker = OdomTargetTracker(TrackerParams())
    rows = []
    lock = None
    final = None
    for f in frames:
        r, err, dyaw = L.eval_frame(f, params)
        rows.append((f["idx"], r.ok, r.partial, err, r.span_x, r.span_y))
        tracker.update_perception(float(f["idx"]), r)
        if tracker.locked and lock is None:
            t = tracker.target_in_odom
            lock = (f["idx"], math.hypot(t[0] - f["truth"][0], t[1] - f["truth"][1]),
                    tracker.lock_frame_info)
        if tracker.locked:
            t = tracker.target_in_odom
            final = math.hypot(t[0] - f["truth"][0], t[1] - f["truth"][1])
    ok = [x for x in rows if x[1]]
    full = [x for x in ok if not x[2]]
    part = [x for x in ok if x[2]]
    ef = np.array([x[3] for x in full]) if full else np.array([np.nan])
    ep = np.array([x[3] for x in part]) if part else np.array([np.nan])
    print("=== %s" % label)
    print("    ok=%d (完整=%d, partial=%d)" % (len(ok), len(full), len(part)))
    print("    完整帧 err: mean=%.3f max=%.3f | partial err: mean=%.3f max=%.3f"
          % (np.nanmean(ef), np.nanmax(ef), np.nanmean(ep), np.nanmax(ep)))
    print("    完整帧明细: " + " ".join("%d:%.3f" % (x[0], x[3]) for x in full))
    print("    tracker 锁定: %s" % (
        "idx=%d err=%.3f 被锁帧(partial,span)=(%.2f,%.2f)" % (lock[0], lock[1], lock[2][0], lock[2][1])
        if lock else "未锁定"))
    print("    末帧锁点误差: %s" % ("%.3f" % final if final is not None else "-"))
    return rows


def main():
    frames = L.load_frames(CLOUD, (4.0, 1.85, 0.0), (4.10, 1.90, 0.15),
                           SIZE, Z_MIN, Z_MAX, 0.31)
    print("frames=%d" % len(frames))
    run(frames, "旧口径 H_odom（truth = T_odom_map ∘ map真值）")
    fixed = []
    for f in frames:
        g = dict(f)
        g["truth"] = TRUTH_CONST
        fixed.append(g)
    run(fixed, "修正口径 H_const（truth 恒为 (4.00,1.85,0)）")
    return 0


if __name__ == "__main__":
    sys.exit(main())
