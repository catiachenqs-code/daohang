#!/usr/bin/env python3
"""汇总 ``mission_manager`` 写出的任务报告 JSON，生成 markdown 表。

用法::

    python3 scripts/summarize_mission_reports.py ~/mission_reports
    python3 scripts/summarize_mission_reports.py <dir> --out summary.md

输出内容（对应执行安排 P4 的验收项）：

- 报告数、站数、成功率；
- ``truth_anchor_err_pos`` / ``truth_anchor_err_yaw`` 的样本数、均值、95 分位；
- 各失败原因计数（按 ``failure_name``，只统计失败站）；
- 逐报告一行的小表。

纯标准库，不依赖 numpy / ROS，可以直接在 Windows 或 WSL 的任意 python3 下跑。
空目录、坏 JSON、缺 ``truth`` 字段都不崩：给出提示并把该项计为"无样本"。
"""
import argparse
import json
import os
import sys

REPORT_GLOB_SUFFIX = ".json"


# ─────────────────────────────────────────────────────────────── 统计基础
def percentile(values, pct):
    """线性插值分位数，与 numpy.percentile 默认口径一致。

    空输入返回 None。``pct`` 取 0–100。
    """
    data = sorted(float(v) for v in values)
    n = len(data)
    if n == 0:
        return None
    if n == 1:
        return data[0]
    if pct <= 0.0:
        return data[0]
    if pct >= 100.0:
        return data[-1]
    pos = (n - 1) * float(pct) / 100.0
    lower = int(pos)
    upper = min(lower + 1, n - 1)
    frac = pos - lower
    return data[lower] + (data[upper] - data[lower]) * frac


def _mean(values):
    data = [float(v) for v in values]
    if not data:
        return None
    return sum(data) / len(data)


def _fmt(value, digits=4):
    if value is None:
        return "—"
    return ("%%.%df" % digits) % value


def _truth_value(entry, key):
    """取站级 truth 字段；缺失/None/非数一律视为无样本。"""
    value = entry.get(key)
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    if value != value or value in (float("inf"), float("-inf")):
        return None
    return value


# ─────────────────────────────────────────────────────────────── 读入
def load_reports(directory):
    """读目录下全部 ``*.json``。

    返回 ``(reports, skipped)``；``skipped`` 是 ``[(文件名, 原因)]``。
    坏文件只记原因，不中断汇总。
    """
    if not os.path.isdir(directory):
        raise NotADirectoryError("不是目录：%s" % directory)
    reports = []
    skipped = []
    for name in sorted(os.listdir(directory)):
        if not name.endswith(REPORT_GLOB_SUFFIX):
            continue
        path = os.path.join(directory, name)
        if not os.path.isfile(path):
            continue
        try:
            with open(path, "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError) as exc:
            skipped.append((name, "读取/解析失败：%s" % exc))
            continue
        if not isinstance(data, dict):
            skipped.append((name, "顶层不是对象"))
            continue
        if "results" not in data or not isinstance(data.get("results"), list):
            skipped.append((name, "缺 results 数组"))
            continue
        reports.append((name, data))
    return reports, skipped


# ─────────────────────────────────────────────────────────────── 汇总
def summarize(reports):
    """把报告列表汇总成统计 dict（全部可 JSON 序列化）。"""
    total_stations = 0
    succeeded = 0
    planned = 0
    truth_pos = []
    truth_yaw = []
    failure_counts = {}
    per_report = []

    for name, report in reports:
        entries = [e for e in report.get("results", []) if isinstance(e, dict)]
        n_stations = len(entries)
        n_ok = sum(1 for e in entries if bool(e.get("success")))
        total_stations += n_stations
        succeeded += n_ok
        planned += int(report.get("stations_planned", 0) or 0)

        for entry in entries:
            if not bool(entry.get("success")):
                reason = str(entry.get("failure_name")
                             or entry.get("failure_reason", "UNKNOWN"))
                failure_counts[reason] = failure_counts.get(reason, 0) + 1
            pos = _truth_value(entry, "truth_anchor_err_pos")
            yaw = _truth_value(entry, "truth_anchor_err_yaw")
            if pos is not None:
                truth_pos.append(pos)
            if yaw is not None:
                truth_yaw.append(yaw)

        per_report.append({
            "file": name,
            "map_id": str(report.get("map_id", "")),
            "stations": n_stations,
            "succeeded": n_ok,
            "planned": int(report.get("stations_planned", 0) or 0),
            "completed": bool(report.get("completed", False)),
            "abort_reason": str(report.get("abort_reason", "")),
            "duration_s": float(report.get("total_duration_s", 0.0) or 0.0),
            "error": str(report.get("error", "")),
        })

    return {
        "reports": len(reports),
        "stations": total_stations,
        "stations_succeeded": succeeded,
        "stations_planned": planned,
        "success_rate": (succeeded / total_stations) if total_stations else None,
        "truth_pos": {
            "count": len(truth_pos),
            "mean": _mean(truth_pos),
            "p95": percentile(truth_pos, 95.0),
        },
        "truth_yaw": {
            "count": len(truth_yaw),
            "mean": _mean(truth_yaw),
            "p95": percentile(truth_yaw, 95.0),
        },
        "failure_counts": failure_counts,
        "per_report": per_report,
    }


def render_markdown(stats, skipped=None):
    """统计 dict -> markdown 文本。"""
    lines = ["# 任务报告汇总", ""]
    if stats["reports"] == 0:
        lines.append("目录内没有可用的任务报告 JSON。")
        lines.append("")
        lines.append("提示：报告默认写到 `~/mission_reports`，"
                     "文件名形如 `mission_report_YYYYmmdd_HHMMSS.json`。")
        if skipped:
            lines.append("")
            lines.append("跳过 %d 个文件：" % len(skipped))
            for name, reason in skipped:
                lines.append("- `%s`：%s" % (name, reason))
        return "\n".join(lines)

    rate = stats["success_rate"]
    lines.append("- 报告数：%d" % stats["reports"])
    lines.append("- 站数：%d（成功 %d，失败 %d，成功率 %s）"
                 % (stats["stations"], stats["stations_succeeded"],
                    stats["stations"] - stats["stations_succeeded"],
                    "—" if rate is None else "%.1f%%" % (rate * 100.0)))
    lines.append("- 计划站数（各报告 stations_planned 之和）：%d"
                 % stats["stations_planned"])
    lines.append("")

    lines.append("## 真值停靠误差（`truth_anchor_err_*`）")
    lines.append("")
    if stats["truth_pos"]["count"] == 0 and stats["truth_yaw"]["count"] == 0:
        lines.append("本批报告没有可用的 `truth_anchor_err_*` 样本："
                     "多为未订阅真值话题（`truth_odom_topic` 未配置）"
                     "或任务在对接前中止。该项计为「无样本」，不参与结论。")
        lines.append("")
    else:
        lines.append("| 指标 | 样本数 | 均值 | 95 分位 |")
        lines.append("|---|---|---|---|")
        for label, key, unit in (("位置误差", "truth_pos", "m"),
                                 ("朝向误差", "truth_yaw", "rad")):
            block = stats[key]
            lines.append("| %s（%s） | %d | %s | %s |"
                         % (label, unit, block["count"],
                            _fmt(block["mean"]), _fmt(block["p95"])))
        lines.append("")
        if stats["truth_pos"]["count"] != stats["stations"]:
            lines.append("注意：真值样本数（%d）少于站数（%d），"
                         "成功率与误差统计的分母不同。"
                         % (stats["truth_pos"]["count"], stats["stations"]))
            lines.append("")

    lines.append("## 失败原因")
    lines.append("")
    if not stats["failure_counts"]:
        lines.append("没有失败站。")
    else:
        lines.append("| 原因 | 次数 |")
        lines.append("|---|---|")
        for reason, count in sorted(stats["failure_counts"].items(),
                                    key=lambda kv: (-kv[1], kv[0])):
            lines.append("| `%s` | %d |" % (reason, count))
    lines.append("")

    lines.append("## 逐报告")
    lines.append("")
    lines.append("| 文件 | map_id | 站数 | 成功 | 完成 | 中止原因 | 用时 s |")
    lines.append("|---|---|---|---|---|---|---|")
    for row in stats["per_report"]:
        lines.append("| `%s` | %s | %d | %d | %s | %s | %.2f |"
                     % (row["file"], row["map_id"] or "—", row["stations"],
                        row["succeeded"], "是" if row["completed"] else "否",
                        row["abort_reason"] or "—", row["duration_s"]))
    lines.append("")

    if skipped:
        lines.append("## 跳过的文件")
        lines.append("")
        for name, reason in skipped:
            lines.append("- `%s`：%s" % (name, reason))
        lines.append("")

    lines.append("> 统计口径：成功率 = 成功站 / 实际执行站（`results` 条数）；"
                 "95 分位用线性插值。`anchor_err_*` 是对接器自估，"
                 "不可用于评测，本表只用 `truth_anchor_err_*`。")
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="汇总 mission_manager 任务报告 JSON，输出 markdown")
    parser.add_argument("directory", help="报告目录（如 ~/mission_reports）")
    parser.add_argument("--out", default=None,
                        help="markdown 输出路径；缺省打印到标准输出")
    parser.add_argument("--json", dest="json_out", default=None,
                        help="同时把统计结果写成 JSON")
    args = parser.parse_args(argv)

    directory = os.path.expanduser(args.directory)
    if not os.path.isdir(directory):
        print("目录不存在：%s" % directory, file=sys.stderr)
        return 2

    reports, skipped = load_reports(directory)
    stats = summarize(reports)
    text = render_markdown(stats, skipped)

    if args.out:
        out_path = os.path.expanduser(args.out)
        parent = os.path.dirname(os.path.abspath(out_path))
        if parent:
            os.makedirs(parent, exist_ok=True)
        with open(out_path, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
        print("已写入 %s" % out_path)
    else:
        print(text)

    if args.json_out:
        json_path = os.path.expanduser(args.json_out)
        with open(json_path, "w", encoding="utf-8") as handle:
            json.dump({"stats": stats,
                       "skipped": [{"file": n, "reason": r}
                                   for n, r in skipped]},
                      handle, ensure_ascii=False, indent=2)
        print("已写入 %s" % json_path)

    if not reports:
        print("提示：目录内没有任务报告 JSON，未做统计。", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
