#!/usr/bin/env python3
"""M2 单用例真值误差四笔账拆解（派工单 #6）。

对每个站位，取"保持校验"静止窗口末时刻 t_end，三路时序（均按仿真时戳）对齐：
  B        = GT base（world）
  est_st   = /docking/relative_pose（station 系，感知锁定 + 里程计推算）
  truth_st = between(nominal, between(T_truth_target, B))
四笔账（矢量合成，不是标量相加）：
  est_err     |est_st|                       对接控制到自身估计的残差
  lock_bias   由 est_st 与 B 反解停靠瞬间的 T_est_target，与真值目标之差
  odom_drift  |T_world_odom(t_end) - T_world_odom(t_lock)|
  residual    truth_vec - est_vec - lock_vec - drift_vec   → 坐标系约定差异 / 其它
"""
import glob
import json
import math
import os
import re
import sys

import numpy as np

case_dir = sys.argv[1]
run_dir = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(case_dir.rstrip("/"))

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


# ---- 站位 nominal ----
rep = sorted(glob.glob(os.path.join(case_dir, "reports", "mission_report_*.json")))[-1]
stations = []
for r in json.load(open(rep, encoding="utf-8")).get("results", []):
    nom = r.get("station_nominal") or {}
    stations.append(((float(nom["x"]), float(nom["y"]), float(nom["yaw"])),
                     r.get("truth_anchor_err_pos"), r.get("anchor_err_pos"), r.get("success")))

# ---- 静止窗口（平移 <0.01 m/s 且旋转 <0.03 rad/s，持续 ≥1.8 s）----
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

print(f"case={os.path.basename(case_dir)}  lock_t={lock_t}  still_windows={[(round(a,1), round(b,1)) for a, b in wins]}")
print("站 | truth_pos | est_pos(控制残差) | 锁定偏差@停靠 | odom漂移 | 残差 | 真值yaw | 备注")
rows = []
last_t_end = None
for nom, truth_pos, est_pos, ok in stations:
    # 按顺序取静止窗口：跳过起点静止（无 rel 样本或 rel 很大），取 rel 与报告 est_pos 匹配的窗口
    t_end = None
    for a, b in wins:
        if (last_t_end is not None and a <= last_t_end + 1.0) or b < (lock_t or 0.0):
            continue
        # 窗口内取与报告 est_pos 最接近的 rel 样本（站位切换会让 rel 跳变，不能取窗口末）
        in_win = rel[(rel[:, 0] >= a - 0.3) & (rel[:, 0] <= b + 0.3)]
        if len(in_win) == 0:
            continue
        err = np.abs(np.hypot(in_win[:, 1], in_win[:, 2]) - float(est_pos))
        k = int(np.argmin(err))
        if err[k] > 0.03:
            continue
        t_end = float(in_win[k, 0])
        last_t_end = t_end
        break
    if t_end is None:
        print(f"- | {truth_pos} | {est_pos} | 未找到匹配的保持窗口")
        continue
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
    row = dict(truth_pos_m=float(np.linalg.norm(truth_vec)), est_pos_m=float(np.linalg.norm(est_vec)),
               lock_bias_m=float(np.linalg.norm(lock_vec)), lock_bias_dyaw_rad=wrap(T_est[2] - tyaw),
               odom_drift_m=float(np.linalg.norm(drift_vec)), odom_drift_yaw_rad=drift_yaw,
               residual_m=float(np.linalg.norm(resid)), truth_yaw_rad=truth_st[2], success=ok,
               t_end=t_end, lock_vec=lock_vec.tolist(), est_vec=est_vec.tolist(), truth_vec=truth_vec.tolist())
    rows.append(row)
    print(f"- | {row['truth_pos_m']:.4f} | {row['est_pos_m']:.4f} | {row['lock_bias_m']:.4f} "
          f"(dyaw {row['lock_bias_dyaw_rad']:+.3f}) | {row['odom_drift_m']:.4f} | {row['residual_m']:.4f} "
          f"| {truth_st[2]:+.4f} | lock_vec=({lock_vec[0]:+.3f},{lock_vec[1]:+.3f}) "
          f"truth_vec=({truth_vec[0]:+.3f},{truth_vec[1]:+.3f}) est_vec=({est_vec[0]:+.3f},{est_vec[1]:+.3f})")

out = os.path.join(case_dir, "error_budget.json")
json.dump({"lock_t": lock_t, "still_windows": wins, "stations": rows},
          open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=2)
print(f"-> {out}")
