#!/usr/bin/env python3
"""M2 单用例真值误差四笔账拆解（派工单 #6；派工单 #18 第 3 项对齐取值口径）。

对每个站位，取"保持校验"静止窗口末时刻 t_end，三路时序（均按仿真时戳）对齐：
  B        = GT base（world）
  est_st   = /docking/relative_pose（station 系，感知锁定 + 里程计推算）
  truth_st = between(nominal, between(T_truth_target, B))
四笔账（矢量合成，不是标量相加）：
  est_err     |est_st|                       对接控制到自身估计的残差
  lock_bias   由 est_st 与 B 反解停靠瞬间的 T_est_target，与真值目标之差
  odom_drift  |T_world_odom(t_end) - T_world_odom(t_lock)|
  residual    truth_vec - est_vec - lock_vec - drift_vec   → 坐标系约定差异 / 其它

派工单 #18 第 3 项（口径打架根因与修复）：
- 旧版"按顺序取**第一个**与报告 est 匹配的静止窗口"，在**单站多次重试**时取到的是
  **首次尝试**（M2-4a 站 0：首次 est 0.08208 / truth 0.08627），而 mission_report
  记的是**末次成功尝试**（attempts=2、duration 22.28 s、anchor_err_pos 0.05694、
  truth 0.05678）→ 3 cm 口径打架。
- 本版：按报告 `attempts` 逐次枚举**每次重试的保持窗口**，全部写进
  `attempts_detail`（窗口 + 该次 est/truth），**规范值（canonical）取最终成功尝试**
  （与 mission_report 同口径），并同时记录 `report_anchor_err_pos` /
  `report_truth_anchor_err_pos` 与差值告警（`est_vs_report_delta_m` 等）。
- 已归档的 `error_budget.json` 属历史证据：默认**不覆盖**（文件已存在且未给
  `--out` 时只打印不写盘）；要出新口径结果请显式 `--out <新路径>`。

用法：
    python3 scripts/m2_error_decompose.py <case_dir> [run_dir] [--out PATH] [--force]
"""
import argparse
import glob
import json
import math
import os
import sys

import numpy as np

MATCH_TOL_M = 0.03        # 与报告 est 的匹配容差（沿用旧版 0.03 m）
MAX_SCAN_WINDOWS = 3      # attempts==1 时最多向前扫描的窗口数

ap = argparse.ArgumentParser()
ap.add_argument("case_dir")
ap.add_argument("run_dir", nargs="?", default=None)
ap.add_argument("--out", default=None, help="输出 JSON 路径（缺省=不覆盖已归档文件）")
ap.add_argument("--force", action="store_true", help="允许覆盖已存在的 error_budget.json")
args = ap.parse_args()

case_dir = args.case_dir
run_dir = args.run_dir or os.path.dirname(case_dir.rstrip("/"))

npz = np.load(os.path.join(case_dir, "telemetry_series.npz"), allow_pickle=True)
gt, odom, rel = npz["gt"], npz["odom"], npz["rel"]
tx, ty, tyaw = [float(v) for v in npz["truth_target"]]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def between(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    dx, dy = b[0] - a[0], b[1] - a[1]
    return (c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2]))


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def invert(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def nearest(arr, t):
    if len(arr) == 0:
        return None
    return arr[int(np.argmin(np.abs(arr[:, 0] - t)))]


def world_odom_at(t):
    g, o = nearest(gt, t), nearest(odom, t)
    if g is None or o is None:
        return None
    return compose((g[1], g[2], g[3]), invert((o[1], o[2], o[3])))


# ---- 站位 nominal（来自 mission_report：末次成功尝试的口径）----
rep = sorted(glob.glob(os.path.join(case_dir, "reports", "mission_report_*.json")))[-1]
stations = []
for r in json.load(open(rep, encoding="utf-8")).get("results", []):
    nom = r.get("station_nominal") or {}
    stations.append({
        "nominal": (float(nom["x"]), float(nom["y"]), float(nom["yaw"])),
        "truth_pos": r.get("truth_anchor_err_pos"),
        "est_pos": r.get("anchor_err_pos"),
        "success": r.get("success"),
        "attempts": int(r.get("attempts", 1) or 1),
        "duration_s": r.get("duration_s"),
        "station_id": r.get("station_id"),
    })

# ---- 静止窗口（平移 <0.01 m/s 且旋转 <0.10 rad/s，持续 ≥1.8 s）----
t = gt[:, 0]
v = np.hypot(np.diff(gt[:, 1]), np.diff(gt[:, 2])) / np.maximum(np.diff(t), 1e-6)
w = np.abs(np.diff(np.unwrap(gt[:, 3]))) / np.maximum(np.diff(t), 1e-6)
still = (v < 0.01) & (w < 0.10)
wins = []
i = 0
while i < len(still):
    if still[i]:
        j = i
        while j < len(still) and still[j]:
            j += 1
        if t[j] - t[i] >= 1.8:
            wins.append((float(t[i]), float(t[j])))
        i = j
    else:
        i += 1

# ---- 锁定时刻：首个 relative_pose 样本（只在锁定后发布）----
lock_t = float(rel[0, 0]) if len(rel) else None
wo_lock = world_odom_at(lock_t) if lock_t else None


def truth_err_at(nom, t_query):
    """给定时刻的真值停靠误差（位置模长、航向）。"""
    g = nearest(gt, t_query)
    if g is None:
        return None, None
    B = (float(g[1]), float(g[2]), float(g[3]))
    truth_st = between(nom, between((tx, ty, tyaw), B))
    return float(math.hypot(truth_st[0], truth_st[1])), truth_st[2]


def decompose_at(nom, t_end):
    """四笔账拆解（t_end = 该次尝试的保持窗口取样时刻）。"""
    g = nearest(gt, t_end)
    B = (float(g[1]), float(g[2]), float(g[3]))
    r_ = nearest(rel, t_end)
    est_st = (float(r_[1]), float(r_[2]), float(r_[3]))
    truth_st = between(nom, between((tx, ty, tyaw), B))
    truth_vec = np.array(truth_st[:2])
    est_vec = np.array(est_st[:2])
    # 反解停靠瞬间感知给出的目标位姿（world；若 odom≠world 先换到 world）
    X = compose(nom, est_st)            # = between(T_est_target, T_odom_base)
    wo_end = world_odom_at(t_end)
    T_est_odom = compose(B if wo_end is None else compose(invert(wo_end), B), invert(X))
    T_est = compose(wo_end, T_est_odom) if wo_end else T_est_odom
    lock_vec = np.array([T_est[0] - tx, T_est[1] - ty])
    drift_vec = np.zeros(2)
    drift_yaw = 0.0
    if wo_lock is not None and wo_end is not None:
        d = between(wo_lock, wo_end)
        drift_vec = np.array([d[0], d[1]])
        drift_yaw = d[2]
    # lock_vec / drift_vec 在 world 系，转到 station 系再与 truth_vec/est_vec 相减
    ang = -(tyaw + nom[2])
    c, s = math.cos(ang), math.sin(ang)
    rot = np.array([[c, -s], [s, c]])
    lock_vec = rot @ lock_vec
    drift_vec = rot @ drift_vec
    resid = truth_vec - est_vec - lock_vec - drift_vec
    return dict(truth_pos_m=float(np.linalg.norm(truth_vec)),
                est_pos_m=float(np.linalg.norm(est_vec)),
                lock_bias_m=float(np.linalg.norm(lock_vec)),
                lock_bias_dyaw_rad=wrap(T_est[2] - tyaw),
                odom_drift_m=float(np.linalg.norm(drift_vec)),
                odom_drift_yaw_rad=drift_yaw,
                residual_m=float(np.linalg.norm(resid)),
                truth_yaw_rad=truth_st[2],
                t_end=t_end,
                lock_vec=lock_vec.tolist(), est_vec=est_vec.tolist(),
                truth_vec=truth_vec.tolist())


print(f"case={os.path.basename(case_dir)}  lock_t={lock_t}  "
      f"still_windows={[(round(a, 1), round(b, 1)) for a, b in wins]}")
print("口径（派工单 #18 第 3 项）：规范值 = **最终成功尝试**（与 mission_report 同口径）；"
      "每次重试窗口另列 attempts_detail。")
print("站 | attempts | 窗口 | est(控制残差) | truth | Δest vs 报告 | Δtruth vs 报告 | 口径")
rows = []
last_t_end = None
for st in stations:
    nom = st["nominal"]
    est_pos = st["est_pos"]
    truth_pos = st["truth_pos"]
    attempts = max(1, st["attempts"])

    # 逐次枚举本站在锁定之后的保持窗口（按报告 attempts 取够本站的尝试窗口）
    cands = []
    for a, b in wins:
        if (last_t_end is not None and a <= last_t_end + 1.0) or b < (lock_t or 0.0):
            continue
        in_win = rel[(rel[:, 0] >= a - 0.3) & (rel[:, 0] <= b + 0.3)]
        if len(in_win) == 0:
            continue
        norms = np.hypot(in_win[:, 1], in_win[:, 2])
        if est_pos is None:
            k = len(in_win) - 1
            delta = float("nan")
        else:
            err = np.abs(norms - float(est_pos))
            k = int(np.argmin(err))
            delta = float(err[k])
        t_sample = float(in_win[k, 0])
        t_truth, _yaw = truth_err_at(nom, t_sample)
        cands.append({
            "window": [round(a, 3), round(b, 3)],
            "t_end": t_sample,
            "est_pos_m": float(norms[k]),
            "truth_pos_m": t_truth,
            "est_vs_report_delta_m": (None if est_pos is None else delta),
            "matches_report": bool(est_pos is not None and delta <= MATCH_TOL_M),
        })
        # attempts==1：找到与报告匹配的就停；否则最多再扫 MAX_SCAN_WINDOWS 个窗口
        if len(cands) >= attempts and any(c["matches_report"] for c in cands):
            break
        if len(cands) >= max(attempts, MAX_SCAN_WINDOWS):
            break

    if not cands:
        print(f"- | {attempts} | - | {est_pos} | {truth_pos} | 未找到匹配的保持窗口")
        continue

    # 规范值 = 最终成功尝试：优先取**最后一个**与报告 est 匹配的窗口；否则取最后一个并告警
    matched = [c for c in cands if c["matches_report"]]
    canonical = matched[-1] if matched else cands[-1]
    if not st["success"]:
        # 失败站从未完成对接：报告 anchor_err_pos 无意义（常为 0），
        # 规范值取最后一次尝试窗口，est 不参与口径告警。
        caliber = "failed_station_last_window"
    elif matched:
        caliber = "report_final_attempt"
    else:
        caliber = "fallback_last_window"
    for c in cands:
        c["is_canonical"] = (c is canonical)

    row = decompose_at(nom, canonical["t_end"])
    last_t_end = canonical["t_end"]      # 下一站只扫本站规范窗口之后的窗口
    row.update({
        "station_id": st["station_id"],
        "success": st["success"],
        "attempts_expected": attempts,
        "attempts_detail": cands,
        "caliber": caliber,
        "report_anchor_err_pos": est_pos,
        "report_truth_anchor_err_pos": truth_pos,
        "est_vs_report_delta_m": (None if est_pos is None
                                  else abs(row["est_pos_m"] - float(est_pos))),
        "truth_vs_report_delta_m": (None if truth_pos is None
                                    else abs(row["truth_pos_m"] - float(truth_pos))),
    })
    rows.append(row)
    print(f"{st['station_id']} | {attempts} | {canonical['window']} | "
          f"{row['est_pos_m']:.4f} | {row['truth_pos_m']:.4f} | "
          f"{'n/a' if row['est_vs_report_delta_m'] is None else '%.4f' % row['est_vs_report_delta_m']} | "
          f"{'n/a' if row['truth_vs_report_delta_m'] is None else '%.4f' % row['truth_vs_report_delta_m']} | "
          f"{caliber}")
    for c in cands:
        mark = "★规范" if c["is_canonical"] else "  重试"
        print(f"    {mark} 窗口={c['window']} t_end={c['t_end']:.2f} "
              f"est={c['est_pos_m']:.4f} truth={c['truth_pos_m']:.4f} "
              f"Δest={c['est_vs_report_delta_m']}")

print("\n站 | truth_pos | est_pos(控制残差) | 锁定偏差@停靠 | odom漂移 | 残差 | 真值yaw")
for row in rows:
    print(f"{row['station_id']} | {row['truth_pos_m']:.4f} | {row['est_pos_m']:.4f} | "
          f"{row['lock_bias_m']:.4f} (dyaw {row['lock_bias_dyaw_rad']:+.3f}) | "
          f"{row['odom_drift_m']:.4f} | {row['residual_m']:.4f} | {row['truth_yaw_rad']:+.4f}")

warn = [r for r in rows
        if r["caliber"] == "fallback_last_window"
        or (r["success"] and (r["est_vs_report_delta_m"] or 0.0) > MATCH_TOL_M)
        or (r["truth_vs_report_delta_m"] or 0.0) > MATCH_TOL_M]
if warn:
    print("\n[WARN] 以下站与 mission_report 口径差 > %.2f m 或未取到报告匹配窗口："
          % MATCH_TOL_M)
    for r in warn:
        print("  站 %s caliber=%s Δest=%s Δtruth=%s"
              % (r["station_id"], r["caliber"],
                 r["est_vs_report_delta_m"], r["truth_vs_report_delta_m"]))

payload = {
    "lock_t": lock_t,
    "still_windows": wins,
    "caliber_note": ("canonical = 最终成功尝试（与 mission_report 同口径）；"
                     "attempts_detail 列出每次重试的保持窗口与该次 est/truth"),
    "stations": rows,
}

default_out = os.path.join(case_dir, "error_budget.json")
out = args.out
if out is None:
    if os.path.exists(default_out) and not args.force:
        print(f"\n[跳过写盘] {default_out} 已存在（归档历史证据保持原样）。"
              f"要出新口径结果请加 --out <新路径>，或 --force 覆盖。")
        sys.exit(0)
    out = default_out
json.dump(payload, open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
print(f"-> {out}")
