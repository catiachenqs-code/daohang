#!/usr/bin/env python3
"""Doorblock 四臂对照统计（run-level，n=8）。

四臂目录：experiments/four_arm/{none,blind,suppress,slow}/run_N/*.jsonl
主要口径：
  - 每轮先算 SR / SPL（4 个任务），再以 **run 为独立单位** 做配对；
  - Wilcoxon 符号秩（双侧）比较 slow/suppress/blind vs none；
  - SR 另给 pooled Fisher（描述性，任务是伪重复，不作为主结论）；
  - bootstrap 95% CI（按 run 重采样配对差）；
  - 3 个臂 vs none + slow vs suppress，共 4 个关键对照；
  - 4 个对照 × 2 指标做 Holm 校正。
输出：
  experiments/2026-10-17_four_arm.md
  experiments/2026-10-17_four_arm.json
  experiments/fig_four_arm.png
"""
import glob
import json
import math
import os

import numpy as np
from scipy.stats import fisher_exact, wilcoxon

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
EXP = os.environ.get("FOUR_ARM_EXP", os.path.join(ROOT, "experiments", "four_arm"))
OUT_MD = os.environ.get(
    "FOUR_ARM_OUT_MD", os.path.join(ROOT, "experiments", "2026-10-17_four_arm.md"))
OUT_JSON = os.environ.get(
    "FOUR_ARM_OUT_JSON", os.path.join(ROOT, "experiments", "2026-10-17_four_arm.json"))
OUT_PNG = os.environ.get(
    "FOUR_ARM_OUT_PNG", os.path.join(ROOT, "experiments", "fig_four_arm.png"))
ARMS = [("none", "无补丁", "#9e9e9e"),
        ("blind", "盲补", "#ef8a62"),
        ("suppress", "仅抑制", "#67a9cf"),
        ("slow", "抑制+降速", "#2166ac")]
BOOT = 10000
RNG = np.random.default_rng(20261017)
plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei"]
plt.rcParams["axes.unicode_minus"] = False


def spl_of(rec):
    if rec.get("result") != "success":
        return 0.0
    l, p = rec.get("straight_m"), rec.get("path_len_gt")
    if not l or not p:
        return 0.0
    return l / max(p, l)


def load_arm(arm):
    """{run_no: [records]}；每轮取最新 jsonl。"""
    out = {}
    for rdir in sorted(glob.glob(os.path.join(EXP, arm, "run_*")),
                       key=lambda d: int(d.rsplit("_", 1)[-1])):
        fs = sorted(glob.glob(os.path.join(rdir, "*.jsonl")),
                    key=os.path.getmtime)
        if not fs:
            continue
        recs = [json.loads(line) for line in open(fs[-1], encoding="utf-8")]
        if recs:
            out[int(rdir.rsplit("_", 1)[-1])] = recs
    return out


def run_metrics(recs):
    n = len(recs)
    succ = sum(1 for r in recs if r.get("result") == "success")
    return {
        "n_tasks": n,
        "n_success": succ,
        "sr": succ / n if n else float("nan"),
        "spl": sum(spl_of(r) for r in recs) / n if n else float("nan"),
    }


def holm(pvals):
    """{'name': p} -> {'name': adjusted}，Holm 逐步校正。"""
    items = [(k, v) for k, v in pvals.items() if v is not None and not math.isnan(v)]
    m = len(items)
    items.sort(key=lambda kv: kv[1])
    adj = {}
    prev = 0.0
    for rank, (k, p) in enumerate(items, start=1):
        val = min(1.0, max(prev, p * (m - rank + 1)))
        adj[k] = val
        prev = val
    for k in pvals:
        adj.setdefault(k, float("nan"))
    return adj


def paired_wilcoxon(a, b):
    """a/b 按 run 对齐；返回 (p, n_pairs, better)。全零差时 p=1。"""
    keys = sorted(set(a) & set(b))
    x = [a[k] for k in keys]
    y = [b[k] for k in keys]
    if len(keys) < 2:
        return float("nan"), len(keys), 0
    diffs = [xx - yy for xx, yy in zip(x, y)]
    if all(abs(d) < 1e-12 for d in diffs):
        return 1.0, len(keys), 0
    try:
        res = wilcoxon(x, y, zero_method="wilcox", alternative="two-sided",
                       method="auto")
        return float(res.pvalue), len(keys), sum(1 for d in diffs if d > 0)
    except ValueError:
        return 1.0, len(keys), sum(1 for d in diffs if d > 0)


def bootstrap_ci(diffs):
    diffs = np.asarray(diffs, dtype=float)
    if len(diffs) < 2:
        return (float("nan"), float("nan"))
    idx = RNG.integers(0, len(diffs), size=(BOOT, len(diffs)))
    means = diffs[idx].mean(axis=1)
    return (float(np.percentile(means, 2.5)), float(np.percentile(means, 97.5)))


def contrast_stats(data, a, b):
    """按 run 对齐的两臂对照（a - b）。"""
    da, db = data[a], data[b]
    keys = sorted(set(da) & set(db))
    if len(keys) < 2:
        return None
    a_sr = {k: run_metrics(da[k])["sr"] for k in keys}
    b_sr = {k: run_metrics(db[k])["sr"] for k in keys}
    a_spl = {k: run_metrics(da[k])["spl"] for k in keys}
    b_spl = {k: run_metrics(db[k])["spl"] for k in keys}
    psr, n, _ = paired_wilcoxon(a_sr, b_sr)
    pspl, _, _ = paired_wilcoxon(a_spl, b_spl)
    dsr = [a_sr[k] - b_sr[k] for k in keys]
    dspl = [a_spl[k] - b_spl[k] for k in keys]
    a_succ = sum(run_metrics(da[k])["n_success"] for k in keys)
    a_task = sum(run_metrics(da[k])["n_tasks"] for k in keys)
    b_succ = sum(run_metrics(db[k])["n_success"] for k in keys)
    b_task = sum(run_metrics(db[k])["n_tasks"] for k in keys)
    p_fisher = float(fisher_exact(
        [[a_succ, a_task - a_succ], [b_succ, b_task - b_succ]])[1])
    return {
        "n_pairs": n,
        "delta_sr": float(np.mean(dsr)),
        "ci_sr": bootstrap_ci(dsr),
        "p_sr": psr,
        "p_spl": pspl,
        "delta_spl": float(np.mean(dspl)),
        "p_fisher": p_fisher,
        "a_succ": a_succ, "a_task": a_task,
        "b_succ": b_succ, "b_task": b_task,
    }


def main():
    data = {arm: load_arm(arm) for arm, _, _ in ARMS}
    if not any(data.values()):
        print("没有 four_arm 数据；先跑 scripts/wsl_four_arm.sh")
        return 1

    base = "none"
    rows = []
    p_sr, p_spl = {}, {}
    for arm, label, _ in ARMS:
        d = data[arm]
        psr = pspl = None
        ci = (0.0, 0.0)
        p_fisher = None
        delta_sr = delta_spl = 0.0
        if not d:
            rows.append((arm, label, 0, float("nan"), float("nan"),
                         float("nan"), float("nan"), None, None, None, None))
            continue
        ms = [run_metrics(recs) for recs in d.values()]
        runs = len(ms)
        sr_mean = float(np.mean([m["sr"] for m in ms]))
        sr_sd = float(np.std([m["sr"] for m in ms], ddof=1)) if runs > 1 else 0.0
        spl_mean = float(np.mean([m["spl"] for m in ms]))
        spl_sd = float(np.std([m["spl"] for m in ms], ddof=1)) if runs > 1 else 0.0
        n_succ = sum(m["n_success"] for m in ms)
        n_task = sum(m["n_tasks"] for m in ms)
        pooled = n_succ / n_task if n_task else float("nan")

        if arm == base:
            p_sr[arm] = p_spl[arm] = None
            delta_sr = delta_spl = 0.0
            ci = (0.0, 0.0)
            p_fisher = None
        else:
            base_d = data[base]
            keys = sorted(set(base_d) & set(d))
            a_sr = {k: run_metrics(base_d[k])["sr"] for k in keys}
            b_sr = {k: run_metrics(d[k])["sr"] for k in keys}
            a_spl = {k: run_metrics(base_d[k])["spl"] for k in keys}
            b_spl = {k: run_metrics(d[k])["spl"] for k in keys}
            psr, n_pair, _ = paired_wilcoxon(b_sr, a_sr)
            pspl, _, better = paired_wilcoxon(b_spl, a_spl)
            p_sr[arm], p_spl[arm] = psr, pspl
            delta_sr = float(np.mean([b_sr[k] - a_sr[k] for k in keys]))
            delta_spl = float(np.mean([b_spl[k] - a_spl[k] for k in keys]))
            ci = bootstrap_ci([b_sr[k] - a_sr[k] for k in keys])
            base_succ = sum(run_metrics(base_d[k])["n_success"] for k in keys)
            base_task = sum(run_metrics(base_d[k])["n_tasks"] for k in keys)
            arm_succ = sum(run_metrics(d[k])["n_success"] for k in keys)
            arm_task = sum(run_metrics(d[k])["n_tasks"] for k in keys)
            p_fisher = float(fisher_exact(
                [[arm_succ, arm_task - arm_succ],
                 [base_succ, base_task - base_succ]])[1])

        rows.append((arm, label, runs, sr_mean, sr_sd, spl_mean, spl_sd,
                     pooled, delta_sr, delta_spl, (ci, psr if arm != base else None,
                                                   p_fisher, pspl if arm != base else None)))

    # Holm：3 个非对照臂 × SR/SPL
    adj_sr = holm({k: v for k, v in p_sr.items() if v is not None})
    adj_spl = holm({k: v for k, v in p_spl.items() if v is not None})

    lines = []
    say = lines.append
    say("# Doorblock 四臂对照（run-level）\n")
    say("数据：`experiments/four_arm/<arm>/run_*`；每轮 4 任务，run 为独立单位。")
    say("主检验：Wilcoxon 符号秩（双侧，按 run 配对）；SR 的 pooled Fisher 仅描述性。")
    say("bootstrap 95% CI 按 run 重采样配对差；Holm 校正 4 个关键对照 × 2 指标。\n")

    say("| 臂 | run | SR 均值±sd | SPL 均值±sd | pooled SR | ΔSR vs none [95% CI] | p_SR | p_Fisher | p_SPL | Holm p_SR | Holm p_SPL |")
    say("|---|---:|---|---|---:|---|---:|---:|---:|---:|---:|")
    for (arm, label, runs, sr_m, sr_sd, spl_m, spl_sd, pooled,
         dsr, dspl, extra) in rows:
        if runs == 0:
            say(f"| {label} | 0 | - | - | - | - | - | - | - | - | - |")
            continue
        ci, psr, pf, pspl = extra
        ci_s = f"[{ci[0]:+.3f}, {ci[1]:+.3f}]" if ci and not math.isnan(ci[0]) else "-"
        psr_s = "-" if psr is None else f"{psr:.4f}"
        pf_s = "-" if pf is None else f"{pf:.4f}"
        pspl_s = "-" if pspl is None else f"{pspl:.4f}"
        asr_s = "-" if arm == base else f"{adj_sr.get(arm, float('nan')):.4f}"
        aspl_s = "-" if arm == base else f"{adj_spl.get(arm, float('nan')):.4f}"
        say(f"| {label} | {runs} | {sr_m:.3f}±{sr_sd:.3f} | "
            f"{spl_m:.3f}±{spl_sd:.3f} | {pooled:.3f} | {dsr:+.3f} {ci_s} | "
            f"{psr_s} | {pf_s} | {pspl_s} | {asr_s} | {aspl_s} |")

    say("\n## 关键对照（run-level，按 run 配对）\n")
    contrasts = [("blind", "none", "盲补 vs 无补丁"),
                 ("suppress", "none", "抑制 vs 无补丁"),
                 ("slow", "suppress", "降速 vs 仅抑制"),
                 ("slow", "none", "降速 vs 无补丁")]
    cstats = {}
    for a, b, label in contrasts:
        st = contrast_stats(data, a, b)
        if st is not None:
            cstats[label] = st
    ch_sr = holm({k: v["p_sr"] for k, v in cstats.items()})
    ch_spl = holm({k: v["p_spl"] for k, v in cstats.items()})
    say("| 对比 | n_pair | ΔSR [95% CI] | p_SR | p_Fisher | ΔSPL | p_SPL | Holm p_SR | Holm p_SPL |")
    say("|---|---:|---|---:|---:|---:|---:|---:|---:|")
    for _, _, label in contrasts:
        st = cstats.get(label)
        if st is None:
            say(f"| {label} | 0 | - | - | - | - | - | - | - |")
            continue
        ci = st["ci_sr"]
        ci_s = f"[{ci[0]:+.3f}, {ci[1]:+.3f}]" if not math.isnan(ci[0]) else "-"
        say(f"| {label} | {st['n_pairs']} | {st['delta_sr']:+.3f} {ci_s} | "
            f"{st['p_sr']:.4f} | {st['p_fisher']:.4f} | {st['delta_spl']:+.3f} | "
            f"{st['p_spl']:.4f} | {ch_sr.get(label, float('nan')):.4f} | "
            f"{ch_spl.get(label, float('nan')):.4f} |")

    say("\n## 读法（诚实边界）\n")
    say("- **n=8 的 run-level Wilcoxon 最小双侧 p≈0.0078**；如果所有 run 同向，才能到显著。")
    say("- 若 `slow` 与 `suppress` 的 SR/SPL 差接近 0，说明“降速”没有独立贡献——")
    say("  这正是旧 `patch_slow` 的问题（它只是不标，等于 suppress）。")
    say("- 若 `suppress` 与 `none` 差接近 0，说明 doorblock 的“抑制”与“不补丁”等价；")
    say("  此时能站住的结论是“盲补在唯一通路会反伤”，不是“语义分档优于不补丁”。")
    say("- pooled Fisher 把 32 个任务当独立样本，p 会偏小；只用于描述。")

    report = "\n".join(lines) + "\n"
    with open(OUT_MD, "w", encoding="utf-8") as f:
        f.write(report)
    print(report)

    payload = {
        "generated": "2026-10-17",
        "arms": {
            arm: {"runs": len(data[arm])} for arm, _, _ in ARMS
        },
        "table": [
            {"arm": r[0], "runs": r[2], "sr_mean": r[3], "sr_sd": r[4],
             "spl_mean": r[5], "spl_sd": r[6], "pooled_sr": r[7]}
            for r in rows
        ],
        "p_sr": p_sr, "p_spl": p_spl,
        "holm_sr": adj_sr, "holm_spl": adj_spl,
        "contrasts": cstats,
    }
    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump(payload, f, ensure_ascii=False, indent=2)

    # ---- figure ----
    fig, axes = plt.subplots(1, 2, figsize=(10, 4.2))
    for ax, key, ylab, title in [
            (axes[0], "sr", "成功率 SR", "任务成功率"),
            (axes[1], "spl", "路径效率 SPL", "路径效率")]:
        for i, (arm, label, color) in enumerate(ARMS):
            d = data[arm]
            if not d:
                continue
            vals = [run_metrics(recs)[key] for recs in d.values()]
            xs = np.full(len(vals), i) + RNG.uniform(-0.08, 0.08, len(vals))
            ax.bar(i, float(np.mean(vals)), width=0.6, color=color, alpha=0.85,
                   label=label)
            ax.scatter(xs, vals, s=16, color="black", alpha=0.65, zorder=3)
            ax.errorbar(i, float(np.mean(vals)),
                        yerr=float(np.std(vals, ddof=1)) if len(vals) > 1 else 0,
                        fmt="none", ecolor="black", capsize=3)
            ax.text(i, min(1.08, float(np.mean(vals)) + 0.04),
                    f"n={len(vals)}", ha="center", fontsize=8)
        ax.set_xticks(range(len(ARMS)))
        ax.set_xticklabels([a[1] for a in ARMS], fontsize=9)
        ax.set_ylabel(ylab)
        ax.set_title(title)
        ax.set_ylim(0, 1.14)
        ax.grid(axis="y", alpha=0.3)
    axes[0].legend(fontsize=8, loc="lower left")
    fig.suptitle("Doorblock 四臂对照（run-level，点=每轮）", fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT_PNG, dpi=150)
    print(f"saved {OUT_MD}\nsaved {OUT_JSON}\nsaved {OUT_PNG}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
