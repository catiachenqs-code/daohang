#!/usr/bin/env python3
"""M2-2 / M2-4a / M2-4b 失败根因的离线只读几何分析（不改任何参数/源码）。

输出：
1) 每轮 Gazebo 真值轨迹的"卡死位置"（最长静止窗口末点）与到真实角墩/网片/lab 占据格的最小距离
2) 计划站位在"先验系"与"真值系"下的世界位姿，及到角墩外角的距离（对照 0.6124 m PolygonStop 外接圆）
"""
import json
import math
import os
import sys

import numpy as np

D = "/mnt/d/导航"
RUNS = {
    "M2-2 矮台车": f"{D}/AIMemory/m2_runs/m2_2_p1/case_1_target_rebar_table_task",
    "M2-4a 扰动差速": f"{D}/AIMemory/m2_runs/m2_4a_p1/case_1_target_flat_task_m2_4",
    "M2-4b 扰动全向": f"{D}/AIMemory/m2_runs/m2_4b_p1/case_1_target_flat_task_m2_4",
}

# 真值（世界系）
TRUTH = {
    "flat": (4.00, 1.85, 0.0),
    "table": (3.60, 1.85, 0.0),
}
# 平放：4 角墩中心 ±0.26、外表面 ±0.36
POST_OUTER = 0.36
POST_CENTER = 0.26
# 矮台车：台面 1.60 x 0.80（物理外廓即台面）
TABLE_HX, TABLE_HY = 0.80, 0.40
POLY_STOP_R = math.hypot(0.48, 0.38)  # 0.6124


def load_map(yaml_path):
    import yaml
    with open(yaml_path, encoding="utf-8") as f:
        meta = yaml.safe_load(f)
    img_path = os.path.join(os.path.dirname(yaml_path), meta["image"])
    with open(img_path, "rb") as f:
        raw = f.read()
    # PGM P5
    assert raw[:2] == b"P5", raw[:2]
    idx = 2
    tokens = []
    while len(tokens) < 3:
        while raw[idx:idx + 1].isspace():
            idx += 1
        if raw[idx:idx + 1] == b"#":
            while raw[idx:idx + 1] != b"\n":
                idx += 1
            continue
        start = idx
        while not raw[idx:idx + 1].isspace():
            idx += 1
        tokens.append(int(raw[start:idx]))
    idx += 1
    w, h, _maxv = tokens
    grid = np.frombuffer(raw[idx:idx + w * h], dtype=np.uint8).reshape(h, w)
    return meta, grid


def world_to_cell(meta, x, y):
    ox, oy = meta["origin"][0], meta["origin"][1]
    res = meta["resolution"]
    return int((x - ox) / res), int((y - oy) / res)


def nearest_occupied_dist(meta, grid, x, y, max_r=1.5):
    res = meta["resolution"]
    occ_thresh = 0.65  # 占据阈值（与 nav2 常见设置一致的近似）
    free_thresh = 0.196
    cx, cy = world_to_cell(meta, x, y)
    r_cells = int(max_r / res)
    best = None
    for dy in range(-r_cells, r_cells + 1):
        for dx in range(-r_cells, r_cells + 1):
            ix, iy = cx + dx, cy + dy
            if ix < 0 or iy < 0 or ix >= grid.shape[1] or iy >= grid.shape[0]:
                continue
            v = grid[iy, ix] / 255.0
            if v < free_thresh:  # 占据（PGM 中黑=占据）
                d = math.hypot(dx * res, dy * res)
                if best is None or d < best:
                    best = d
    return best


def obb_dist(px, py, bx, by, byaw, hl, hw):
    cb, sb = math.cos(byaw), math.sin(byaw)
    dx, dy = px - bx, py - by
    lx = cb * dx + sb * dy
    ly = -sb * dx + cb * dy
    ox = max(0.0, abs(lx) - hl)
    oy = max(0.0, abs(ly) - hw)
    return math.hypot(ox, oy)


def stuck_pose(gt):
    """最长静止窗口的末点（速度 < 0.01 m/s 持续 >= 5 s 仿真时间）。"""
    if gt.shape[0] < 10:
        return None, 0.0
    t = gt[:, 0]
    x, y = gt[:, 1], gt[:, 2]
    dt = np.diff(t)
    dt[dt <= 0] = 1e-3
    v = np.hypot(np.diff(x), np.diff(y)) / dt
    still = v < 0.01
    best_len, best_end, cur_len = 0.0, None, 0.0
    for i, s in enumerate(still):
        if s:
            cur_len += dt[i]
            if cur_len > best_len:
                best_len, best_end = cur_len, i + 1
        else:
            cur_len = 0.0
    if best_end is None:
        return None, 0.0
    return gt[best_end], best_len


def main():
    meta, grid = load_map(f"{D}/ranger_mini_v3_nav2/maps/lab.yaml")
    print("lab map: %dx%d res=%.3f origin=(%.3f,%.3f)"
          % (grid.shape[1], grid.shape[0], meta["resolution"],
             meta["origin"][0], meta["origin"][1]))
    print("PolygonStop 外接圆半径 = %.4f m" % POLY_STOP_R)
    print()
    for name, case in RUNS.items():
        npz = os.path.join(case, "telemetry_series.npz")
        if not os.path.exists(npz):
            print(f"--- {name}: 缺 {npz}")
            continue
        z = np.load(npz, allow_pickle=True)
        gt = z["gt"]
        truth = z["truth_target"]
        print(f"=== {name} ===")
        print("  真值目标 (%.2f, %.2f, %.3f)  gt 样本 %d  末点 t=%.1f"
              % (truth[0], truth[1], truth[2], gt.shape[0], gt[-1, 0]))
        pose, still_s = stuck_pose(gt)
        if pose is not None:
            sx, sy, syaw = pose[1], pose[2], pose[3]
            print("  最长静止窗口 %.1f s，末点位姿 (%.3f, %.3f, yaw=%.3f)"
                  % (still_s, sx, sy, syaw))
            print("    → lab 占据格最近距离 ≈ %.3f m" %
                  (nearest_occupied_dist(meta, grid, sx, sy) or -1))
            if "table" in name or "M2-2" in name:
                d = obb_dist(sx, sy, truth[0], truth[1], truth[2], TABLE_HX, TABLE_HY)
                print("    → 到台车物理外廓(1.60x0.80) 距离 = %.3f m" % d)
            else:
                # 到 4 个角墩外角与角墩盒
                best_corner, best_box = 1e9, 1e9
                for sxn in (-1, 1):
                    for syn in (-1, 1):
                        cx = truth[0] + sxn * POST_OUTER
                        cy = truth[1] + syn * POST_OUTER
                        best_corner = min(best_corner,
                                          math.hypot(sx - cx, sy - cy))
                        bx = truth[0] + sxn * POST_CENTER
                        by = truth[1] + syn * POST_CENTER
                        best_box = min(best_box,
                                       obb_dist(sx, sy, bx, by, truth[2], 0.10, 0.10))
                print("    → 到最近角墩外角 = %.3f m；到最近角墩盒 = %.3f m"
                      % (best_corner, best_box))
        print()

    # 计划站位在先验系 vs 真值系下的世界位姿（M2-4 扰动先验）
    print("=== M2-4 计划站位：先验系 vs 真值系 ===")
    prior = (4.40, 1.90, 0.4117994)
    truth = TRUTH["flat"]
    stations = [(0, (-1.0261215932167727, 0.7150000000000003, -0.5235987755982983)),
                (1, (1.0261215932167729, 0.7149999999999999, -2.617993877991495))]
    for sid, (lx, ly, lyaw) in stations:
        for label, (bx, by, byaw) in (("先验系", prior), ("真值系", truth)):
            wx = bx + math.cos(byaw) * lx - math.sin(byaw) * ly
            wy = by + math.sin(byaw) * lx + math.cos(byaw) * ly
            wyaw = byaw + lyaw
            # staging = 沿车头反方向后退 0.60
            stx = wx - 0.60 * math.cos(wyaw)
            sty = wy - 0.60 * math.sin(wyaw)
            best = 1e9
            for sxn in (-1, 1):
                for syn in (-1, 1):
                    cx = truth[0] + sxn * POST_OUTER
                    cy = truth[1] + syn * POST_OUTER
                    best = min(best, math.hypot(wx - cx, wy - cy))
            best_st = 1e9
            for sxn in (-1, 1):
                for syn in (-1, 1):
                    cx = truth[0] + sxn * POST_OUTER
                    cy = truth[1] + syn * POST_OUTER
                    best_st = min(best_st, math.hypot(stx - cx, sty - cy))
            print("  站 %d %s: 站位世界 (%.3f, %.3f, yaw=%.3f) 到最近角墩外角 %.3f m | "
                  "预备位 (%.3f, %.3f) 到最近角墩外角 %.3f m"
                  % (sid, label, wx, wy, wyaw, best, stx, sty, best_st))
    print()
    print("=== M2-2 计划站位（先验 rough=(3.65,1.90,0.08)，真值 (3.60,1.85,0.0)）===")
    prior_t = (3.65, 1.90, 0.08)
    truth_t = TRUTH["table"]
    m22_stations = [(0, (-0.6499999999999994, 1.052627944162883, -1.0471975511965983)),
                    (1, (-0.4499999999999994, 1.052627944162883, -1.0471975511965983)),
                    (2, (-0.04999999999999938, 1.052627944162883, -1.0471975511965983)),
                    (3, (1.4526279441628827, 0.44999999999999984, -2.617993877991495))]
    for sid, (lx, ly, lyaw) in m22_stations:
        for label, (bx, by, byaw) in (("先验系", prior_t), ("真值系", truth_t)):
            wx = bx + math.cos(byaw) * lx - math.sin(byaw) * ly
            wy = by + math.sin(byaw) * lx + math.cos(byaw) * ly
            wyaw = byaw + lyaw
            d_true = obb_dist(wx, wy, truth_t[0], truth_t[1], truth_t[2],
                              TABLE_HX, TABLE_HY)
            d_prior = obb_dist(wx, wy, prior_t[0], prior_t[1], prior_t[2],
                               TABLE_HX, TABLE_HY)
            print("  站 %d %s: 世界 (%.3f, %.3f, yaw=%.3f) | 到真实台面 %.3f m | "
                  "到先验台面 %.3f m" % (sid, label, wx, wy, wyaw, d_true, d_prior))


if __name__ == "__main__":
    main()
