#!/usr/bin/env python3
"""接口字段使用点追踪：每个 msg/srv/action 字段在哪儿写、在哪儿读。

为什么需要它：改接口前得知道哪个字段一动就牵连一片。更要紧的是找出
两类危险字段：

  * **只写不读**：生产方辛苦填了，消费方从来不看。白算。
  * **只读不写**：消费方读到的永远是默认值。这类最坑——不报错，
    表现成"功能不生效"或"精度莫名很差"，查半天查不出来。

做法是静态 AST 分析。字段访问靠"根变量名白名单"识别
（``msg.xxx`` / ``result.xxx`` / ``req.xxx`` 这类），因为
``station.id`` 和 ``node.id`` 分不清是消息还是普通对象。

用法：
    python scripts/audit_msg_fields.py [--md out.md]
"""
from __future__ import annotations

import argparse
import ast
import os
import re

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
IFACE_DIR = os.path.join(REPO, "ranger_mini_v3_interfaces")

PACKAGES = [
    "ranger_mini_v3_stationplan",
    "ranger_mini_v3_docking",
    "ranger_mini_v3_mission",
    "ranger_mini_v3_targetperception",
    "ranger_mini_v3_sim_ext",
    "ranger_mini_v3_navigation",
]

# 只有这些根变量名后面的 .field 才当成"消息字段访问"。
# 太宽会误报（cfg.foo / params.foo / self.foo 全进来了）。
ROOTS = {
    "msg", "m", "out", "result", "res", "req", "request", "resp",
    "response", "goal", "feedback", "report", "task_map", "taskmap",
    "station", "plan", "prior", "reply", "ret", "dock_result",
    "action_result", "node_msg", "rebarnode", "detection",
    # 实测补充：mission_manager 用 docking/res/wrapped 承接结果，
    # msg_adapters 用 n 遍历 RebarNode，不加会漏掉真实读取
    "docking", "wrapped", "n", "node_list", "fb", "rebar", "fbb",
}

# 消息里除字段外的其他东西：常量、注释
CONST_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_/\[\]]*\s+[A-Z][A-Z0-9_]*\s*=")


def parse_interface(path):
    """解析 .msg/.srv/.action -> [(字段名, 类型, 段落)]。

    段落：msg / request / response / goal / result / feedback
    """
    with open(path, "r", encoding="utf-8") as handle:
        lines = handle.readlines()

    ext = os.path.splitext(path)[1]
    if ext == ".msg":
        sections = [("msg", lines)]
    else:
        parts = []
        current = []
        for line in lines:
            if line.strip() == "---":
                parts.append(current)
                current = []
            else:
                current.append(line)
        parts.append(current)
        if ext == ".srv":
            names = ["request", "response"]
        else:
            names = ["goal", "result", "feedback"]
        sections = list(zip(names, parts))

    fields = []
    for section, body in sections:
        for line in body:
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            if CONST_RE.match(stripped):
                continue
            # 类型 名字  [注释]
            match = re.match(r"^([A-Za-z_][A-Za-z0-9_/\[\]]*)\s+"
                             r"([a-z][A-Za-z0-9_]*)\s*(?:#.*)?$", stripped)
            if not match:
                continue
            fields.append((match.group(2), match.group(1), section))
    return fields


def scan_python(path):
    """返回 (writes, reads)：{field: [(文件, 行号, 根变量)]}。

    writes: 赋值目标或构造关键字参数
    reads : 其他属性访问
    """
    try:
        with open(path, "r", encoding="utf-8") as handle:
            tree = ast.parse(handle.read())
    except (SyntaxError, UnicodeDecodeError):
        return {}, {}

    writes: dict[str, list] = {}
    reads: dict[str, list] = {}

    def root_name(node):
        while isinstance(node, ast.Attribute):
            node = node.value
        return node.id if isinstance(node, ast.Name) else None

    def add(bucket, field, lineno, root):
        bucket.setdefault(field, []).append((lineno, root))

    # 赋值：out.field = ... 以及链式 out.a.b.c = ...（整条链都算写）
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Attribute):
                    root = root_name(target)
                    if root not in ROOTS:
                        continue
                    cursor = target
                    while isinstance(cursor, ast.Attribute):
                        add(writes, cursor.attr, node.lineno, root)
                        cursor = cursor.value

    # 集合修改：out.results.append(...) / extend / pop / clear
    # 这类不经过 Assign，但语义上是写
    MUTATORS = {"append", "extend", "pop", "clear", "insert", "remove"}
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            if node.func.attr in MUTATORS and isinstance(node.func.value, ast.Attribute):
                root = root_name(node.func.value)
                if root in ROOTS:
                    add(writes, node.func.value.attr, node.lineno, root)

    # 构造：Foo(field=value) —— 关键字参数名即字段名
    for node in ast.walk(tree):
        if isinstance(node, ast.Call):
            for keyword in node.keywords:
                if keyword.arg:
                    add(writes, keyword.arg, node.lineno, "<构造>")

    # 读取：所有属性访问（排除已被 assign 捕获的写目标）
    written_nodes = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Attribute):
                    written_nodes.add(id(target))

    for node in ast.walk(tree):
        if not isinstance(node, ast.Attribute):
            continue
        root = root_name(node)
        if root not in ROOTS:
            continue
        if id(node) in written_nodes:
            continue
        add(reads, node.attr, node.lineno, root)

    return writes, reads


def collect_python_files():
    out = []
    for pkg in PACKAGES:
        pkg_dir = os.path.join(REPO, pkg)
        if not os.path.isdir(pkg_dir):
            continue
        for root, dirs, files in os.walk(pkg_dir):
            dirs[:] = [d for d in dirs if d not in
                       {"__pycache__", "build", "install", "log", ".git"}]
            for name in files:
                if name.endswith(".py"):
                    out.append(os.path.join(root, name))
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--md", default="")
    args = parser.parse_args()

    files = collect_python_files()
    all_writes: dict[str, list] = {}
    all_reads: dict[str, list] = {}
    for path in files:
        rel = os.path.relpath(path, REPO).replace("\\", "/")
        writes, reads = scan_python(path)
        for field, hits in writes.items():
            for lineno, root in hits:
                all_writes.setdefault(field, []).append((rel, lineno, root))
        for field, hits in reads.items():
            for lineno, root in hits:
                all_reads.setdefault(field, []).append((rel, lineno, root))

    interfaces = []
    for kind in ("msg", "srv", "action"):
        d = os.path.join(IFACE_DIR, kind)
        if not os.path.isdir(d):
            continue
        for name in sorted(os.listdir(d)):
            if not name.endswith("." + kind):
                continue
            path = os.path.join(d, name)
            interfaces.append((name, kind, parse_interface(path)))

    # 字段名在多少个消息里出现过。只在 1 个消息里出现的，统计结论可靠；
    # 出现多次的（id / result / state / confidence）分不清归属，只能参考。
    field_owners: dict[str, set] = {}
    for name, _, fields in interfaces:
        for field, _, _ in fields:
            field_owners.setdefault(field, set()).add(name)

    lines = []

    def emit(text=""):
        lines.append(text)

    emit("# 接口字段使用点追踪")
    emit()
    emit("由 `scripts/audit_msg_fields.py` 静态分析生成。")
    emit()
    emit("**识别方式**：只认 `msg.` / `result.` / `req.` / `goal.` / `docking.` 等"
         "白名单根变量后面的字段访问，以及构造时的关键字参数。"
         "计数是**下限**——`self._x.field` 这种链式访问会漏。")
    emit()
    emit("**「唯一性」列是关键**：")
    emit()
    emit("- `唯一` = 这个字段名只在一个消息里出现，读/写统计**归属明确，结论可靠**。")
    emit("- `同名` = 字段名在多个消息里都有（如 `id`、`result`、`state`），"
         "统计会把不同消息的访问混在一起，**只能当参考，别据此下结论**。")
    emit()
    emit("**三类危险字段**：")
    emit()
    emit("- `只读不写`：消费方读到的永远是默认值。不报错，表现成「功能不生效」。")
    emit("- `只写不读`：生产方白填，没人消费。")
    emit("- `未使用`：整条链路都没碰过。")
    emit()

    dangerous = {"readonly": [], "writeonly": [], "unused": []}

    for name, kind, fields in interfaces:
        emit(f"## `{name}`（{kind}）")
        emit()
        emit("| 字段 | 段 | 写入 | 读取 | 唯一性 | 状态 |")
        emit("|---|---|---|---|---|---|")

        for field, ftype, section in fields:
            n_write = len(all_writes.get(field, []))
            n_read = len(all_reads.get(field, []))
            unique = len(field_owners.get(field, ())) == 1
            uniq_text = "唯一" if unique else "同名"

            if n_write and n_read:
                status = "双向"
            elif n_write and not n_read:
                status = "**只写不读**"
                dangerous["writeonly"].append(
                    (name, field, section, unique, all_writes[field]))
            elif n_read and not n_write:
                status = "**只读不写**"
                dangerous["readonly"].append(
                    (name, field, section, unique, all_reads[field]))
            else:
                status = "**未使用**"
                dangerous["unused"].append((name, field, section, unique))
            emit(f"| `{field}` | {section} | {n_write} | {n_read} | "
                 f"{uniq_text} | {status} |")

        emit()

    emit("---")
    emit()
    emit("## 危险字段明细")
    emit()
    emit("**只列「唯一」的**——同名字段的统计分不清归属，列出来会误导。")
    emit()

    titles = [
        ("readonly", "只读不写（读到的永远是默认值）"),
        ("writeonly", "只写不读（生产方白填）"),
    ]
    for key, title in titles:
        items = [it for it in dangerous[key] if it[3]]
        emit(f"### {title}")
        emit()
        if not items:
            emit("无（唯一命名字段里没有这一类）。")
            emit()
            continue
        for name, field, section, unique, hits in items:
            emit(f"- **`{name}.{field}`**（{section}），{len(hits)} 处：")
            for rel, lineno, root in hits[:6]:
                emit(f"  - `{rel}:{lineno}` `{root}.{field}`")
            if len(hits) > 6:
                emit(f"  - ……另有 {len(hits) - 6} 处")
            emit()

    emit("### 完全未使用")
    emit()
    unused_unique = [it for it in dangerous["unused"] if it[3]]
    unused_shared = [it for it in dangerous["unused"] if not it[3]]
    if unused_unique:
        for name, field, section, unique in unused_unique:
            emit(f"- **`{name}.{field}`**（{section}）")
        emit()
    else:
        emit("唯一命名字段里没有完全未使用的。")
        emit()
    if unused_shared:
        emit("同名字段里没抓到访问的（**可能是白名单漏了，也可能是真没用**，"
             "需要人工 grep 确认）：")
        emit()
        for name, field, section, unique in unused_shared:
            emit(f"- `{name}.{field}`（{section}）")
        emit()

    emit("---")
    emit()
    emit("## 同名高危字段（需人工核对）")
    emit()
    emit("下面这些字段名在多个消息里存在，统计结果不可靠，但值得单独看一眼：")
    emit()
    shared_danger = []
    for key in ("readonly", "writeonly"):
        for name, field, section, unique, hits in dangerous[key]:
            if not unique:
                shared_danger.append((key, name, field, section, len(hits)))
    if shared_danger:
        emit("| 消息.字段 | 现象 | 命中数 |")
        emit("|---|---|---|")
        for key, name, field, section, n in shared_danger:
            kind_text = "只读不写" if key == "readonly" else "只写不读"
            emit(f"| `{name}.{field}` | {kind_text} | {n} |")
        emit()
    else:
        emit("无。")
        emit()

    text = "\n".join(lines)
    if args.md:
        out = args.md if os.path.isabs(args.md) else os.path.join(REPO, args.md)
        with open(out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
        print(f"报告已写入 {out}")
    else:
        print(text)


if __name__ == "__main__":
    main()
