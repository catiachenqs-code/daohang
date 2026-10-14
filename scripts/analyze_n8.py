#!/usr/bin/env python3
"""n=8 加浓批跑分析：语义分档（_on）vs 盲补（_on_noclassifier）vs 无补丁（pile_*）。

用法（Windows 侧）: python scripts/analyze_n8.py
口径与 analyze_matrix.py 一致：每轮取最新 jsonl；SPL 失败=0。
Wilcoxon 两个口径：任务聚合（诚实版，n=任务数）+ (run,task) 伪配对
（实用版，机器人论文常用，注明伪重复）。样本量如实标注（守则二：
结论强度 ≤ 数据强度）。
"""
import glob
import json
import os

from analyze_matrix import TASKS, spl_of, wilcoxon

EXP = os.path.join(os.path.dirname(__file__), "..", "experiments")
PILES = ["pile_light", "pile_heavy", "pile_doorblock"]
COND_DIRS = [("无补丁", "{c}"), ("盲补", "{c}_on_noclassifier"),
             ("语义分档", "{c}_on")]


def load(cond_dirs):
    """{cond名: {(run, task): rec}}，每轮取最新 jsonl（与 analyze_matrix 同口径）。"""
    out = {}
    for name, pat in cond_dirs:
        d = {}
        for cdir in sorted(glob.glob(os.path.join(EXP, pat))):
            for rdir in sorted(glob.glob(os.path.join(cdir, "run_*"))):
                fs = sorted(glob.glob(os.path.join(rdir, "*.jsonl")),
                            key=os.path.getmtime)
                if not fs:
                    continue
                for line in open(fs[-1], encoding="utf-8"):
                    rec = json.loads(line)
                    d[(os.path.basename(rdir), rec["task_id"])] = rec
        out[name] = d
    return out


def agg(d, tasks=None):
    """(SR, SPL均值, n任务记录)。"""
    recs = list(d.values())
    if tasks:
        recs = [v for (r, t), v in d.items() if t in tasks]
    n = len(recs)
    sr = sum(1 for r in recs if r["result"] == "success") / n if n else float("nan")
    spl = sum(spl_of(r) for r in recs) / n if n else float("nan")
    return sr, spl, n


def paired(data_a, data_b, pile_label=None):
    """(run,task) 伪配对：同任务下按 run 序号对齐取 min(n)。返回配对列表。"""
    pairs = []
    for task in TASKS:
        a = [spl_of(v) for (r, t), v in sorted(data_a.items()) if t == task]
        b = [spl_of(v) for (r, t), v in sorted(data_b.items()) if t == task]
        for x, y in zip(a, b):
            pairs.append((x, y))
    return pairs


def main():
    lines = []
    say = lines.append
    say("# n=8 加浓批跑 · 语义分档三方对照（2026-10-14 13:05 数据冻结）\n")
    say("口径：每轮取最新 jsonl；SPL=成功 l/max(p,l)、失败 0（与 analyze_matrix 同）；")
    say("Wilcoxon 双侧，scipy 口径；(run,task) 配对为伪重复（论文常用，如实标注）。\n")

    for pile in PILES:
        data = load([(nm, pat.format(c=pile)) for nm, pat in COND_DIRS])
        say(f"\n## {pile}\n")
        say(f"| 条件 | n轮 | SR | SPL |")
        say(f"|---|---|---|---|")
        runs_n = {}
        for nm, _ in COND_DIRS:
            d = data[nm]
            nr = len({r for (r, t) in d})
            runs_n[nm] = nr
            sr, spl, n = agg(d)
            say(f"| {nm} | {nr} | {sr:.3f} | {spl:.3f} |")
        say("")
        for a, b in [("语义分档", "无补丁"), ("语义分档", "盲补"), ("盲补", "无补丁")]:
            pairs = paired(data[a], data[b])
            if len(pairs) < 5:
                say(f"- Wilcoxon SPL {a} vs {b}：配对 {len(pairs)} 个（<5，只报方向，"
                    f"{a} 更好 {sum(1 for x, y in pairs if x > y)}/{len(pairs)}）")
                continue
            w, n, z, p = wilcoxon(pairs)
            better = sum(1 for x, y in pairs if x > y)
            zs = f" z={z:+.2f}" if z is not None else ""
            say(f"- Wilcoxon SPL {a} vs {b}：配对 {len(pairs)} 个（{a} 更好 "
                f"{better}/{len(pairs)}）W={w:.0f} n={n}{zs} **p={p:.4f}**"
                f"{'（<0.05 显著）' if p is not None and p < 0.05 else ''}")
        say("")

    report = "\n".join(lines)
    print(report)
    out = os.path.join(EXP, "2026-10-14_n8加浓_语义分档首表.md")
    with open(out, "w", encoding="utf-8") as f:
        f.write(report)
    print(f"\n已写入 {out}")


if __name__ == "__main__":
    main()
