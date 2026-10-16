#!/usr/bin/env python3
"""n=8 加浓三方对照图：3 pile × 3 条件 的 SR/SPL 分组柱状图。"""
import glob
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from analyze_matrix import spl_of

EXP = os.path.join(os.path.dirname(__file__), "..", "experiments")
PILES = [("pile_light", "轻档 light\n(off_path 噪音)"),
         ("pile_heavy", "重档 heavy\n(block_path 挡路)"),
         ("pile_doorblock", "门档 doorblock\n(block_corridor)")]
CONDS = [("无补丁", "{c}", "#9e9e9e"),
         ("盲补标记", "{c}_on_noclassifier", "#ef8a62"),
         ("语义分档", "{c}_on", "#2166ac")]
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


def load(cdir):
    recs = []
    for rdir in sorted(glob.glob(os.path.join(EXP, cdir, "run_*"))):
        fs = sorted(glob.glob(os.path.join(rdir, "*.jsonl")),
                    key=os.path.getmtime)
        if not fs:
            continue
        recs += [json.loads(l) for l in open(fs[-1], encoding="utf-8")]
    return recs


def main():
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    width = 0.26
    for ax, metric, ylab in [(axes[0], "sr", "成功率 SR"),
                             (axes[1], "spl", "路径效率 SPL")]:
        for j, (nm, pat, color) in enumerate(CONDS):
            xs, ys, ns = [], [], []
            for i, (pile, _) in enumerate(PILES):
                recs = load(pat.format(c=pile))
                if not recs:
                    continue
                xs.append(i + (j - 1) * width)
                if metric == "sr":
                    ys.append(sum(1 for r in recs if r["result"] == "success")
                              / len(recs))
                else:
                    ys.append(sum(spl_of(r) for r in recs) / len(recs))
                ns.append(len({r["task_id"] for r in recs}) and
                          len(glob.glob(os.path.join(EXP, pat.format(c=pile),
                                                     "run_*"))) // 4)
            bars = ax.bar(xs, ys, width, label=nm, color=color)
            for x, y, n in zip(xs, ys, ns):
                ax.text(x, y + 0.01, f"n{n}", ha="center", fontsize=7)
        ax.set_xticks(range(len(PILES)))
        ax.set_xticklabels([p[1] for p in PILES], fontsize=9)
        ax.set_ylabel(ylab)
        ax.set_ylim(0, 1.12)
        ax.grid(axis="y", alpha=0.3)
    axes[0].legend(loc="lower left", fontsize=9)
    fig.suptitle("语义分档三方对照（n=8 加浓批跑，2026-10-14）", fontsize=12)
    fig.tight_layout()
    out = os.path.join(EXP, "fig_n8_语义分档三方对照.png")
    fig.savefig(out, dpi=150)
    print("saved", out)


if __name__ == "__main__":
    main()
