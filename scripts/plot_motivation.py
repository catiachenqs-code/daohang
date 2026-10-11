#!/usr/bin/env python3
"""Motivation 实验论文图：SPL 箱线图 + SR 柱状图（matplotlib，n=全部轮次）。

用法: python scripts/plot_motivation.py
产物: experiments/fig_motivation.png （300 dpi，可直接进开题 PPT）
"""
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

EXP = os.path.join(os.path.dirname(__file__), "..", "experiments")
CONDS = [("baseline", "baseline\n(零变化)"), ("pile_offpath", "pile_offpath\n(变化在路径外)"),
         ("pile_light", "pile_light\n(轻变化)"), ("pile_heavy", "pile_heavy\n(重变化)"),
         ("pile_doorblock", "pile_doorblock\n(门洞收窄)")]
TASKS = ["g1_west_mid", "g2_ne_change_zone", "g3_se_corner", "g4_home"]


def spl_of(rec):
    if rec.get("result") != "success":
        return 0.0
    l, p = rec.get("straight_m"), rec.get("path_len_gt")
    return l / max(p, l) if l and p else 0.0


def load():
    """{(cond): [(task, spl, result)]} 每轮取最新 jsonl。"""
    out = {c: [] for c, _ in CONDS}
    for c, _ in CONDS:
        for rdir in sorted(glob.glob(os.path.join(EXP, c, "run_*"))):
            fs = sorted(glob.glob(os.path.join(rdir, "*.jsonl")),
                        key=os.path.getmtime)
            if not fs:
                continue
            for line in open(fs[-1], encoding="utf-8"):
                rec = json.loads(line)
                out[c].append((rec["task_id"], spl_of(rec), rec["result"]))
    return out


def main():
    data = load()
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))

    labels = [lbl for _, lbl in CONDS]
    xs = range(len(CONDS))

    # 左图：任务级 SPL 箱线图（每点 = 一个任务一轮）
    box_data = [[s for _, s, _ in data[c]] for c, _ in CONDS]
    bp = ax1.boxplot(box_data, tick_labels=labels, showmeans=True, widths=0.55)
    for i, (c, _) in enumerate(CONDS):
        ys = data[c] and [s for _, s, _ in data[c]]
        ax1.scatter([i + 1] * len(ys), ys, s=9, alpha=0.45, color="#4477aa",
                    zorder=3)
    ax1.set_ylabel("SPL（任务级，失败=0）")
    ax1.set_title("路径效率成功率 SPL 随变化强度")
    ax1.set_ylim(-0.05, 1.1)
    ax1.grid(axis="y", alpha=0.3)

    # 右图：SR 柱状图 + n 标注
    srs = []
    for c, _ in CONDS:
        rs = [r for _, _, r in data[c]]
        srs.append(sum(1 for r in rs if r == "success") / len(rs) if rs else 0)
    bars = ax2.bar(list(xs), srs, color=["#777777", "#99cc99", "#eecc66", "#cc6666"])
    for i, (sr, (c, _)) in enumerate(zip(srs, CONDS)):
        n = len(data[c])
        ax2.text(i, sr + 0.02, f"{sr:.0%}\n(n={n}轮)", ha="center", fontsize=9)
    ax2.set_xticks(list(xs), labels)
    ax2.set_ylabel("SR（成功率）")
    ax2.set_ylim(0, 1.25)
    ax2.set_title("任务成功率随变化强度")
    ax2.grid(axis="y", alpha=0.3)

    fig.suptitle("Motivation：静态地图导航在环境变化下的退化（patrol_a ×轮次）",
                 y=1.02)
    out = os.path.join(EXP, "fig_motivation.png")
    fig.tight_layout()
    fig.savefig(out, dpi=300, bbox_inches="tight")
    print("saved:", out)


if __name__ == "__main__":
    main()
