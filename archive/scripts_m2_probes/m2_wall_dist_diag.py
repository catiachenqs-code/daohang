#!/usr/bin/env python3
"""把三份报告里的计划站位（target 系）换算到世界系，量化与隔断墙/目标外廓的距离，
对照 PolygonStop 外接圆 0.6124 m 与规划侧旋转包络需求 0.6524 m。纯只读分析。"""
import json
import math
import os
import glob

D = "/mnt/d/导航"
POLY_R = math.hypot(0.48, 0.38)          # 0.6124
PLAN_REQ = POLY_R + 0.04                 # 0.6524

# 世界中的隔断墙（SDF: wall_partition_south / north，box 0.20 x 1.0/1.2）
WALLS = {
    "wall_partition_south": (5.70, 1.80, 0.10, 0.50),   # cx, cy, half_x, half_y
    "wall_partition_north": (5.70, 4.90, 0.10, 0.60),
}
TARGETS = {
    "flat": dict(truth=(4.00, 1.85, 0.0), prior=(4.40, 1.90, 0.4117994),
                 hx=0.36, hy=0.36),
    "table": dict(truth=(3.60, 1.85, 0.0), prior=(3.65, 1.90, 0.08),
                  hx=0.80, hy=0.40),
}
RUNS = [
    ("M2-2 矮台车", f"{D}/AIMemory/m2_runs/m2_2_p1/case_1_target_rebar_table_task", "table"),
    ("M2-4a 扰动差速", f"{D}/AIMemory/m2_runs/m2_4a_p1/case_1_target_flat_task_m2_4", "flat"),
    ("M2-4b 扰动全向", f"{D}/AIMemory/m2_runs/m2_4b_p1/case_1_target_flat_task_m2_4", "flat"),
]
STAGING_OFFSET = 0.60


def obb_dist(px, py, cx, cy, hl, hw):
    ox = max(0.0, abs(px - cx) - hl)
    oy = max(0.0, abs(py - cy) - hw)
    return math.hypot(ox, oy)


def to_world(local, frame):
    lx, ly, lyaw = local
    bx, by, byaw = frame
    return (bx + math.cos(byaw) * lx - math.sin(byaw) * ly,
            by + math.sin(byaw) * lx + math.cos(byaw) * ly,
            byaw + lyaw)


def main():
    print("PolygonStop 外接圆 = %.4f m；规划侧旋转包络需求 = %.4f m" % (POLY_R, PLAN_REQ))
    print()
    for name, case, key in RUNS:
        rep = sorted(glob.glob(os.path.join(case, "reports", "mission_report_*.json")))
        if not rep:
            print(f"--- {name}: 无报告")
            continue
        data = json.load(open(rep[-1], encoding="utf-8"))
        tgt = TARGETS[key]
        print("=== %s ===" % name)
        for r in data["results"]:
            nom = r["station_nominal"]
            local = (nom["x"], nom["y"], nom["yaw"])
            for label, frame in (("先验系", tgt["prior"]), ("真值系", tgt["truth"])):
                wx, wy, wyaw = to_world(local, frame)
                stx = wx - STAGING_OFFSET * math.cos(wyaw)
                sty = wy - STAGING_OFFSET * math.sin(wyaw)
                dw = min(obb_dist(wx, wy, *w) for w in WALLS.values())
                dws = min(obb_dist(stx, sty, *w) for w in WALLS.values())
                dt = obb_dist(wx, wy, tgt["truth"][0], tgt["truth"][1],
                              tgt["hx"], tgt["hy"])
                dts = obb_dist(stx, sty, tgt["truth"][0], tgt["truth"][1],
                               tgt["hx"], tgt["hy"])
                flag_s = "  <<< 预备位违反 PolygonStop" if dws < POLY_R else ""
                flag_t = "  <<< 站位违反 PolygonStop" if dw < POLY_R else ""
                print("  站 %d %s: 站位(%.3f,%.3f,yaw=%.3f) 墙距 %.3f 目标距 %.3f%s | "
                      "预备(%.3f,%.3f) 墙距 %.3f 目标距 %.3f%s"
                      % (r["station_id"], label, wx, wy, wyaw, dw, dt, flag_t,
                         stx, sty, dws, dts, flag_s))
        print()


if __name__ == "__main__":
    main()
