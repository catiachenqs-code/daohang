#!/usr/bin/env python3
"""盘点所有标了「假设值/推算/未核实」的参数，输出待实测清单。

技术路线 v2 开头写明"标假设值的数字没有实测"，但这些标记散在十几个
yaml 和代码默认值里，没有一张总表。M0 核对参数、M2 定指标都要用它。

输出：参数名、所在文件、行号、当前值、标记类型。
"影响链路"和"实测方法"两列由人补（脚本无法判断语义）。

用法：
    python scripts/audit_assumed_values.py [--md out.md]
"""
from __future__ import annotations

import argparse
import os
import re
import sys

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

PACKAGES = [
    "ranger_mini_v3_stationplan",
    "ranger_mini_v3_docking",
    "ranger_mini_v3_mission",
    "ranger_mini_v3_targetperception",
    "ranger_mini_v3_sim_ext",
    "ranger_mini_v3_slam",
    "ranger_mini_v3_nav2",
]

# 标记词 -> 归一化类型。顺序有意义：先匹配更具体的。
MARKERS = [
    ("推算假设值", "推算+假设"),
    ("假设值", "假设值"),
    ("推算", "推算"),
    ("未核实", "未核实"),
    ("占位", "占位"),
    ("待标定", "待标定"),
    ("待实测", "待实测"),
    ("TODO", "TODO"),
]

# yaml 里 key: value  # 注释
YAML_KV = re.compile(r"^\s*([A-Za-z_][A-Za-z0-9_]*)\s*:\s*([^#]*?)\s*(?:#\s*(.*))?$")
# 代码里 declare_parameter('name', value)  # 注释
PY_DECLARE = re.compile(
    r"declare_parameter\(\s*['\"]([A-Za-z_][A-Za-z0-9_]*)['\"]\s*,\s*(.+?)\)\s*(?:#\s*(.*))?$")
# 代码里 _PARAMS 元组 ("name", value),  # 注释
PY_TUPLE = re.compile(
    r"\(\s*['\"]([A-Za-z_][A-Za-z0-9_]*)['\"]\s*,\s*(.+?)\)\s*,?\s*(?:#\s*(.*))?$")


def classify(text):
    """返回标记类型；没标返回 None。"""
    if not text:
        return None
    for needle, label in MARKERS:
        if needle in text:
            return label
    return None


def is_standalone_marker(text):
    """上一行是否是"纯标记注释"，如 ``# 【假设值】未调参``、``# 假设值``。

    只有这种才向上继承。段落说明性的注释（"相机外参（假设值，待标定）"）
    描述的是整段，硬绑到下一行的单个参数上会错配——例如把
    ``odom_frame: "odom"`` 标成假设值。
    """
    body = text.lstrip("# ").strip()
    if not body:
        return False
    for needle, _ in MARKERS:
        if needle in body:
            # 标记必须紧跟在注释开头（前面最多几个字符，如「【】」），
            # 出现在句尾的多半是段落说明，继承下来会错配到下一个参数
            head = body.split(needle)[0]
            return len(head) <= 6
    return False


def clean_value(value):
    """去掉 Python 类型注解前缀，如 ``float = 0.10`` -> ``0.10``。"""
    value = value.strip()
    match = re.match(r"^[A-Za-z_][A-Za-z0-9_\[\], ]*\s*=\s*(.+)$", value)
    if match and not value.startswith(("'", '"', "[")):
        return match.group(1).strip()
    return value


def scan_file(path):
    """返回 [(行号, 参数名, 值, 标记类型, 标记文本)]。"""
    hits = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        lines = handle.readlines()

    for lineno, raw in enumerate(lines, 1):
        line = raw.rstrip("\n")
        stripped = line.strip()
        if stripped.startswith("#"):
            continue

        for pattern in (YAML_KV, PY_DECLARE, PY_TUPLE):
            match = pattern.search(line)
            if not match:
                continue
            name, value = match.group(1), clean_value(match.group(2))
            comment = match.group(3) or ""

            kind = classify(comment)
            origin = "同行"
            # 标记也可能在上一行。分两种：
            #   - 上一行是"纯标记注释" -> 高置信，确实针对本参数
            #   - 上一行是句尾带标记的说明 -> 中置信，可能描述整段，
            #     标成「上一行?」由人确认，不丢项也不假装确定
            if kind is None and lineno >= 2:
                prev = lines[lineno - 2].strip()
                if prev.startswith("#"):
                    prev_kind = classify(prev)
                    if prev_kind:
                        kind = prev_kind
                        comment = prev.lstrip("# ").strip()
                        origin = "上一行" if is_standalone_marker(prev) else "上一行?"
            if kind is None:
                continue
            if not value:
                continue
            hits.append((lineno, name, value, kind, comment[:80], origin))
            break
    return hits


def scan_section_markers(path):
    """整段性的假设值声明（"所有阈值均为假设值"这种），没有逐参数标注。

    这类说明覆盖的是文件/模块级，无法绑到单个参数上，单独列出来提醒：
    该文件里的参数默认值整体可信度低。
    """
    hits = []
    with open(path, "r", encoding="utf-8", errors="replace") as handle:
        for lineno, raw in enumerate(handle, 1):
            line = raw.strip()
            if not line.startswith("#"):
                continue
            kind = classify(line)
            if not kind:
                continue
            body = line.lstrip("# ").strip()
            # 只收"整段/全部/一律/均为"这类范围词，避免和逐参数标记重复
            if any(word in body for word in
                   ("所有", "全部", "一律", "均为", "逐项", "均为假设")):
                hits.append((lineno, kind, body[:100]))
    return hits


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--md", default="")
    args = parser.parse_args()

    rows = []
    sections = []
    for pkg in PACKAGES:
        pkg_dir = os.path.join(REPO, pkg)
        if not os.path.isdir(pkg_dir):
            continue
        for root, dirs, files in os.walk(pkg_dir):
            dirs[:] = [d for d in dirs if d not in
                       {"__pycache__", "build", "install", "log", ".git"}]
            for name in sorted(files):
                if not name.endswith((".yaml", ".yml", ".py")):
                    continue
                if name.startswith("test_") or name.endswith("_test.py"):
                    continue
                path = os.path.join(root, name)
                rel = os.path.relpath(path, REPO).replace("\\", "/")
                for lineno, pname, value, kind, comment, origin in scan_file(path):
                    rows.append((rel, lineno, pname, value, kind, comment, origin))
                for lineno, kind, body in scan_section_markers(path):
                    sections.append((rel, lineno, kind, body))

    # 去重：同一 (文件, 参数名) 只留第一次（代码默认值与 yaml 往往成对出现）
    seen = set()
    unique = []
    for row in rows:
        key = (row[0], row[2])
        if key in seen:
            continue
        seen.add(key)
        unique.append(row)

    lines = []
    lines.append("# 假设值待实测清单")
    lines.append("")
    lines.append("由 `scripts/audit_assumed_values.py` 扫描生成。技术路线 v2 开头写明"
                 "「标假设值的数字没有实测」，这里是全量出处。")
    lines.append("")
    lines.append("按包分组。`推算` 表示能从上文文件算出来但没验证，`假设值` 表示纯粹拍的。")
    lines.append("")
    lines.append("「标记来源」列：`同行` = 注释就写在这一行；`上一行` = 上一行是纯标记注释；"
                 "`上一行?` = 上一行是句尾带标记的说明，可能描述整段而非这一个参数，**需人工确认**。")
    lines.append("")

    by_pkg: dict[str, list] = {}
    for row in unique:
        pkg = row[0].split("/", 1)[0]
        by_pkg.setdefault(pkg, []).append(row)

    total = 0
    for pkg in PACKAGES:
        if pkg not in by_pkg:
            continue
        items = by_pkg[pkg]
        total += len(items)
        lines.append(f"## {pkg}（{len(items)} 项）")
        lines.append("")
        lines.append("| 参数 | 当前值 | 类型 | 标记来源 | 位置 | 原注释 |")
        lines.append("|---|---|---|---|---|---|")
        for rel, lineno, pname, value, kind, comment, origin in items:
            short = rel.split("/", 1)[1]
            comment = comment.replace("|", "\\|")
            lines.append(f"| `{pname}` | `{value}` | {kind} | {origin} | "
                         f"`{short}:{lineno}` | {comment} |")
        lines.append("")

    lines.append("---")
    lines.append("")
    lines.append(f"合计 **{total}** 项待实测/待核对参数。")
    lines.append("")

    if sections:
        lines.append("## 附：整段式假设值声明")
        lines.append("")
        lines.append("这些是文件/模块级说明（「所有参数均为假设值」），"
                     "无法绑到单个参数上，但意味着该文件的默认值整体可信度低。")
        lines.append("")
        lines.append("| 文件 | 行号 | 说明 |")
        lines.append("|---|---|---|")
        seen_sections = set()
        for rel, lineno, kind, body in sections:
            key = (rel, body)
            if key in seen_sections:
                continue
            seen_sections.add(key)
            short = rel.split("/", 1)[-1] if "/" in rel else rel
            lines.append(f"| `{short}` | {lineno} | {body.replace('|', '\\|')} |")
        lines.append("")

    text = "\n".join(lines)
    if args.md:
        out = args.md if os.path.isabs(args.md) else os.path.join(REPO, args.md)
        with open(out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
        print(f"报告已写入 {out}，共 {total} 项")
    else:
        print(text)


if __name__ == "__main__":
    main()
