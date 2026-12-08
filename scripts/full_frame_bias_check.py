#!/usr/bin/env python3
"""定位 case_1 残留锁定偏差：拆开看完整帧自身的偏差矢量（是否系统性偏一侧）。"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "ranger_mini_v3_targetperception"))
import lock_quality_gate_replay as L  # noqa: E402
from ranger_mini_v3_targetperception.fitting import FitParams  # noqa: E402

frames = L.load_frames(os.path.join(HERE, "..", "AIMemory/m2_runs/m2_1_diag_p1/cloud"),
                       (4.0, 1.85, 0.0), (4.10, 1.90, 0.15), (0.58, 0.58), 0.45, 0.60, 0.31)
rows = []
for f in frames:
    r, err, dyaw = L.eval_frame(f, FitParams())
    if not r.ok:
        continue
    ex, ey = r.x - f["truth"][0], r.y - f["truth"][1]
    rows.append((f["idx"], err, ex, ey, r.partial, r.span_x, r.span_y, r.reason))

full = [r for r in rows if not r[4]]
part = [r for r in rows if r[4]]
print("ok 帧 %d（完整 %d / partial %d）" % (len(rows), len(full), len(part)))
print("\n== 完整帧（partial=False）偏差矢量")
for r in sorted(full, key=lambda v: v[1]):
    print("idx=%2d |err|=%.3f vec=(%+.3f,%+.3f) span=(%.2f,%.2f) reason=%s" % (r[0], r[1], r[2], r[3], r[5], r[6], r[7]))
if full:
    mx = sum(r[2] for r in full) / len(full)
    my = sum(r[3] for r in full) / len(full)
    print("完整帧均值偏差矢量=(%+.3f,%+.3f) |mean|=%.3f" % (mx, my, math.hypot(mx, my)))
    print("完整帧 |err| 均值=%.3f 最小=%.3f 最大=%.3f" % (
        sum(r[1] for r in full) / len(full), min(r[1] for r in full), max(r[1] for r in full)))
print("\n== partial 帧（对照）")
for r in sorted(part, key=lambda v: v[1]):
    print("idx=%2d |err|=%.3f vec=(%+.3f,%+.3f) span=(%.2f,%.2f)" % (r[0], r[1], r[2], r[3], r[5], r[6]))
