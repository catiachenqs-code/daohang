#!/usr/bin/env python3
"""Motivation 矩阵分析：blocked-path 几何标注 + 任务级配对 Wilcoxon。

用法（Windows 侧直接跑）:
    python scripts/analyze_matrix.py            # 分析 experiments/ 下全部数据

设计（与 2026-10-10_motivation首表.md 配套）:
  1. 挡路标注: 巡逻是固定顺序 spawn→g1→g2→g3→g4，每段线段已知；
     事件的所有历史位姿（spawn/move 各坐标）距该线段 < BLOCK_R 即标注
     "挡此任务的路"。删除事件单独标注（删的是"障碍的消失"，不挡路）。
     v2 升级方向: 用静态图离线重放全局规划器取真实路径（当前用直线段近似，
     过道/门洞处会低估——记录里已注明）。
  2. Wilcoxon 符号秩检验（手写，正态近似 + 结 tie 校正，无 scipy 依赖）:
     - 诚实版: 按任务聚合（每条件 4 个配对点，n 太小只报方向）
     - 实用版: 按 (run, task) 配对（伪重复，机器人论文常用，注明口径）
  3. 主指标 SPL（失败任务=0，全程有定义）；makespan 只对双成功对配对（次报）。
"""
import glob
import itertools
import json
import math
import os
import sys

import yaml

EXP = os.path.join(os.path.dirname(__file__), "..", "experiments")
CONDS = ["baseline", "pile_offpath", "pile_light", "pile_heavy", "pile_doorblock"]
TASKS = ["g1_west_mid", "g2_ne_change_zone", "g3_se_corner", "g4_home"]
GOALS = {"g1_west_mid": (3.5, 3.2), "g2_ne_change_zone": (8.0, 4.4),
         "g3_se_corner": (9.8, 1.3), "g4_home": (2.6, 2.2)}
PATROL = [(2.3, 2.4)] + [GOALS[t] for t in TASKS]   # spawn→g1→g2→g3→g4
BLOCK_R = 0.9   # 料堆半径0.29+车半宽0.35+余量；点到线段距离阈值(m)

# 剧本事件位姿（人工录入自 scenarios/*.yaml；事件的全部历史位置）
EVENTS = {
    "pile_offpath": [("spawn", (2.0, 5.0)), ("spawn", (10.9, 5.0))],
    "pile_light":   [("spawn", (8.0, 2.6)), ("move", (9.6, 4.3))],
    "pile_heavy":   [("spawn", (8.2, 1.4)), ("spawn", (9.8, 4.5)),
                     ("move",  (6.6, 4.0)), ("spawn", (2.6, 1.2)),
                     ("delete", (4.0, 1.85))],   # delete=障碍消失，反向标注
    "pile_doorblock": [("spawn", (5.7, 3.35))],
}

# 手工标注覆盖（优先于几何）：直线代理会"穿墙"，隔断强制东西通行走门洞
# (5.7,3.4)——卡在门里的料堆按构造挡所有过门任务。
HAND_OVERRIDE = {
    "pile_doorblock": {"g1_west_mid": False, "g2_ne_change_zone": True,
                       "g3_se_corner": True, "g4_home": True},
}


def dist_seg(p, a, b):
    """点 p 到线段 ab 的距离。"""
    ax, ay = a; bx, by = b; px, py = p
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    if L2 == 0:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def blocked_labels(cond):
    """返回 {task: True/False}——该条件的事件是否挡此任务的路。

    任务 j 的路径 = 巡逻段[j-1] → 巡逻段[j]（含起点段 spawn→g1）。
    """
    if cond in HAND_OVERRIDE:
        return dict(HAND_OVERRIDE[cond])
    labels = {}
    for j, task in enumerate(TASKS):
        seg = (PATROL[j], PATROL[j + 1])
        hit = False
        for act, pos in EVENTS.get(cond, []):
            d = dist_seg(pos, *seg)
            if act == "delete":
                continue          # 删除不挡路（空间反而变大）
            if d < BLOCK_R:
                hit = True
        labels[task] = hit
    return labels


def wilcoxon(pairs):
    """Wilcoxon 符号秩（双侧）。scipy 优先（并列/连续性校正经世界验证），
    无 scipy 环境退回手写正态近似（结果仅供粗看，论文口径以 scipy 为准）。"""
    d = [y - x for x, y in pairs]
    try:
        from scipy.stats import wilcoxon as sw
        res = sw(d, zero_method="wilcox", alternative="two-sided",
                 method="auto")
        return (float(res.statistic), len([v for v in d if v != 0]),
                float(res.zstatistic) if hasattr(res, "zstatistic")
                and res.zstatistic is not None else None,
                float(res.pvalue))
    except ImportError:
        pass
    d = [v for v in d if v != 0]
    n = len(d)
    if n < 5:
        return (None, n, None, None)
    ranked = sorted((abs(v), i) for i, v in enumerate(d))
    ranks = [0.0] * n
    i = 0
    while i < len(ranked):
        j = i
        while j + 1 < len(ranked) and ranked[j + 1][0] == ranked[i][0]:
            j += 1
        avg = (i + 1 + j + 1) / 2.0
        for k in range(i, j + 1):
            ranks[ranked[k][1]] = avg
        i = j + 1
    w_plus = sum(r for r, v in zip(ranks, d) if v > 0)
    mu = n * (n + 1) / 4.0
    tie_term, vals, i = 0.0, sorted(abs(v) for v in d), 0
    while i < n:
        j = i
        while j + 1 < n and vals[j + 1] == vals[i]:
            j += 1
        t = j - i + 1
        if t > 1:
            tie_term += t ** 3 - t
        i = j + 1
    var = n * (n + 1) * (2 * n + 1) / 24.0 - tie_term / 48.0
    z = (w_plus - mu) / math.sqrt(var) if var > 0 else 0.0
    p = 2 * (1 - 0.5 * (1 + math.erf(abs(z) / math.sqrt(2))))
    return (w_plus, n, z, p)


def load_all():
    """{(cond, run, task): record} —— 每轮取最新 jsonl（目录里可能叠历史文件）。"""
    data = {}
    for c in CONDS:
        for rdir in sorted(glob.glob(os.path.join(EXP, c, "run_*"))):
            fs = sorted(glob.glob(os.path.join(rdir, "*.jsonl")),
                        key=os.path.getmtime)
            if not fs:
                continue
            run = os.path.basename(rdir)
            for line in open(fs[-1], encoding="utf-8"):
                rec = json.loads(line)
                data[(c, run, rec["task_id"])] = rec
    return data


def spl_of(rec):
    """单任务 SPL：成功 = l/max(p,l)（与 eval_metrics.spl 同口径），失败 = 0。"""
    if rec.get("result") != "success":
        return 0.0
    l, p = rec.get("straight_m"), rec.get("path_len_gt")
    if not l or not p:
        return 0.0
    return l / max(p, l)


def main():
    data = load_all()
    runs = {c: sorted({k[1] for k in data if k[0] == c}) for c in CONDS}
    print(f"数据量: " + ", ".join(f"{c}={len(runs[c])}轮" for c in CONDS))
    print()

    # ---- 1. 挡路标注 ----
    print("## 挡路标注（点到巡逻线段距离 < %.1fm；delete 不计）" % BLOCK_R)
    for c in CONDS[1:]:
        if c not in EVENTS:
            continue
        lab = blocked_labels(c)
        hit = [t for t, v in lab.items() if v]
        print(f"  {c:<13} 挡路任务: {hit if hit else '（无）'}")
    print()

    # ---- 2. 挡路 × 不挡路 的 SPL 掉幅（合并 light+heavy）----
    print("## 挡路 vs 不挡路：相对 baseline 的 SPL 变化（合并 light+heavy）")
    base = {k: spl_of(v) for k, v in data.items() if k[0] == "baseline"}
    for flag, name in [(True, "挡路任务"), (False, "不挡路任务")]:
        deltas, nb = [], 0
        for c in ["pile_light", "pile_heavy", "pile_doorblock"]:
            lab = blocked_labels(c)
            for (cc, run, task), rec in data.items():
                if cc != c or lab.get(task) != flag:
                    continue
                b = [v for (bc, br, bt), v in base.items() if bt == task]
                if b:
                    deltas.append(spl_of(rec) - sum(b) / len(b))
        if deltas:
            print(f"  {name}: n={len(deltas)}, ΔSPL 均值={sum(deltas)/len(deltas):+.3f}")
    print()

    # ---- 3. 配对 Wilcoxon（SPL）----
    print("## 配对 Wilcoxon：各条件 vs baseline（SPL）")
    for c in CONDS[1:]:
        if c not in EVENTS:
            continue
        pairs_taskmean = []      # 诚实版：按任务聚合（n=4，只报方向）
        pairs_runtask = []       # 实用版：(run,task) 伪配对
        for task in TASKS:
            bs = [spl_of(v) for k, v in data.items()
                  if k[0] == "baseline" and k[2] == task]
            cs = [spl_of(v) for k, v in data.items()
                  if k[0] == c and k[2] == task]
            if bs and cs:
                pairs_taskmean.append((sum(bs) / len(bs), sum(cs) / len(cs)))
            for i in range(min(len(bs), len(cs))):
                pairs_runtask.append((bs[i], cs[i]))
        drops = sum(1 for b, c2 in pairs_runtask if c2 < b)
        w, n, z, p = wilcoxon(pairs_runtask)
        zs = f" z={z:+.2f}" if z is not None else "（精确法，无 z）"
        ps = f"W={w:.0f} n={n}{zs} p={p:.4f}" if p is not None \
            else f"n={n}（<5，只报方向）"
        print(f"  baseline vs {c:<13} 配对{len(pairs_runtask)}个 "
              f"（其中变差 {drops} 个）  {ps}")
    print()

    # ---- 4. 任务×条件 明细 ----
    print("## 任务×条件：SPL 均值（轮均值）/ 成功率")
    header = f"  {'任务':<20}" + "".join(f"{c:<22}" for c in CONDS)
    print(header)
    for task in TASKS:
        row = f"  {task:<20}"
        for c in CONDS:
            rs = [v for k, v in data.items() if k[0] == c and k[2] == task]
            if not rs:
                row += f"{'-':<22}"
                continue
            sr = sum(1 for r in rs if r["result"] == "success") / len(rs)
            sp = sum(spl_of(r) for r in rs) / len(rs)
            row += f"SPL {sp:.2f} SR {sr:.0%} ({len(rs)})".ljust(22)
        print(row)
    print()
    print("(口径: 实用版 (run,task) 伪配对为论文常用但存在伪重复；诚实版 n=4 只能看方向)")


if __name__ == "__main__":
    sys.exit(main())
