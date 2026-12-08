#!/usr/bin/env python3
"""103 帧回放：列出锁定后仍被平滑进锁点的帧及其自身误差，判断锁点是否被锁定后帧拖偏。"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))
import lock_quality_gate_replay as L  # noqa: E402
from ranger_mini_v3_targetperception.fitting import FitParams  # noqa: E402
from ranger_mini_v3_targetperception.tracker import OdomTargetTracker, TrackerParams  # noqa: E402

frames = L.load_frames(os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud"),
                       (4.0, 1.85, 0.0), (4.10, 1.90, 0.15), (0.58, 0.58), 0.45, 0.60, 0.31)
tr = OdomTargetTracker(TrackerParams())

def lock_err(truth):
    t = tr.target_in_odom
    return ((t[0] - truth[0]) ** 2 + (t[1] - truth[1]) ** 2) ** 0.5


for f in frames:
    r, err, dyaw = L.eval_frame(f, FitParams())
    before = tr.target_in_odom
    ok = tr.update_perception(f["idx"] * 0.1, r, (0.0, 0.0, 0.0))
    if tr.locked and ok and before is not None:
        print("idx=%2d 帧自身err=%.3f partial=%s span=(%.2f,%.2f) -> 锁点err %.3f" % (
            f["idx"], err, r.partial, r.span_x, r.span_y, lock_err(f["truth"])))
