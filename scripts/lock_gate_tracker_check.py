#!/usr/bin/env python3
"""用真实 OdomTargetTracker 跑 103 帧，验证 gate_N2 落地后首次锁定帧与误差。"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..",
                                "ranger_mini_v3_targetperception"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lock_quality_gate_replay as L  # noqa: E402
from ranger_mini_v3_targetperception.fitting import FitParams  # noqa: E402
from ranger_mini_v3_targetperception.tracker import OdomTargetTracker, TrackerParams  # noqa: E402

frames = L.load_frames("AIMemory/m2_runs/m2_1_diag_p1/cloud", (4.0, 1.85, 0.0),
                       (4.10, 1.90, 0.15), (0.58, 0.58), 0.45, 0.60, 0.31)
for label, params in (("gate_N2+full", TrackerParams()),
                      ("gate_N2 only", TrackerParams(require_full_frame_for_lock=False)),
                      ("legacy", TrackerParams(lock_consistency_m=99.0,
                                               lock_consistency_yaw_rad=99.0,
                                               require_full_frame_for_lock=False))):
    tr = OdomTargetTracker(params)
    hit = None
    for f in frames:
        r, err, dyaw = L.eval_frame(f, FitParams())
        tr.update_perception(f["idx"] * 0.1, r, (0.0, 0.0, 0.0))
        if tr.locked and hit is None:
            hit = (f["idx"], err, dyaw, tr.lock_frame_info)
            break
    print("%-14s lock_idx=%s err=%s dyaw=%s info=%s" % (
        label, hit[0] if hit else None,
        "%.3f" % hit[1] if hit else None,
        "%.3f" % hit[2] if hit else None, hit[3] if hit else None))
