#!/usr/bin/env python3
"""103 帧真实回放：统计锁定后有多少帧被漂移抑制按住、是否触发重锁、锁定点最终误差。"""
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
for label, params in (("hold_on (默认)", TrackerParams()),
                      ("hold_off (对照)", TrackerParams(lock_hold_gate_m=99.0,
                                                        lock_hold_gate_yaw_rad=99.0))):
    tr = OdomTargetTracker(params)
    locked_at = None
    held = accepted = rejected = 0
    relocks = 0
    prev = None
    for f in frames:
        r, err, dyaw = L.eval_frame(f, FitParams())
        ok = tr.update_perception(f["idx"] * 0.1, r, (0.0, 0.0, 0.0))
        if tr.locked and locked_at is None:
            locked_at = f["idx"]
            prev = tr.target_in_odom
        elif tr.locked:
            if ok:
                accepted += 1
                moved = ((tr.target_in_odom[0] - prev[0]) ** 2
                         + (tr.target_in_odom[1] - prev[1]) ** 2) ** 0.5
                if moved > tr.params.lock_hold_gate_m:
                    relocks += 1
            else:
                held += 1
            prev = tr.target_in_odom
    last_truth = frames[-1]["truth"]   # 拟合在 odom 系，真值取逐帧 truth（同一段回放里为常量）
    tx, ty = tr.target_in_odom[0], tr.target_in_odom[1]
    final_err = ((tx - last_truth[0]) ** 2 + (ty - last_truth[1]) ** 2) ** 0.5
    print("%-16s lock_idx=%s post-lock: accepted=%d held=%d relocks=%d final_err=%.3f m" % (
        label, locked_at, accepted, held, relocks, final_err))
