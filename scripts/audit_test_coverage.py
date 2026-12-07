#!/usr/bin/env python3
"""单测覆盖矩阵：源码里的公共函数/方法，哪些有测试、哪些一条都没有。

为什么需要它：五个包加起来 246 个测试，但"测试多"不等于"覆盖全"。
按文件数看不出哪个函数没人管，尤其是 M1 新加的 T1–T5 验收点。

做法是**静态引用分析**，不跑测试：
  * 从源码 AST 取公共符号（顶层函数、类、类的公共方法）
  * 从测试 AST 取 import 了谁、调用了谁
  * 符号被某个测试文件直接 import 或通过模块别名调用 -> 记为覆盖

局限（写进报告，别当精确覆盖率用）：
  * 只认直接引用。通过 Node/launch 间接生效的函数算"未覆盖"，
    即使它确实被端到端冒烟跑过。
  * 不认反射、getattr、参数化里的字符串。

用法：
    python scripts/audit_test_coverage.py [--md out.md]
"""
from __future__ import annotations

import argparse
import ast
import os

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

PACKAGES = [
    "ranger_mini_v3_stationplan",
    "ranger_mini_v3_docking",
    "ranger_mini_v3_mission",
    "ranger_mini_v3_targetperception",
    "ranger_mini_v3_sim_ext",
]

# 这些不算"待测业务逻辑"
SKIP_NAMES = {"main", "__init__", "__main__"}


def source_symbols(path, module):
    """源码里的公共符号 -> [(module, qualname, kind, lineno)]。

    kind: function / class / method
    """
    with open(path, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())

    out = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef):
            if node.name.startswith("_") or node.name in SKIP_NAMES:
                continue
            out.append((module, node.name, "function", node.lineno))
        elif isinstance(node, ast.ClassDef):
            if node.name.startswith("_"):
                continue
            out.append((module, node.name, "class", node.lineno))
            for sub in node.body:
                if not isinstance(sub, ast.FunctionDef):
                    continue
                if sub.name.startswith("_") or sub.name in SKIP_NAMES:
                    continue
                out.append((module, f"{node.name}.{sub.name}", "method",
                            sub.lineno))
    return out


def test_references(path):
    """测试文件引用了什么。

    返回 (direct, aliases, calls, attrs)：
      direct:  {符号名: 来源模块}
      aliases: {别名: 模块名}
      calls:   {(基名或 None, 被调名)}
      attrs:   所有出现过的属性名（含非调用的属性访问，如 target.xyz）
    """
    with open(path, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())

    direct = {}
    aliases = {}
    calls = set()
    attrs = set()

    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            mod = (node.module or "").split(".")[-1]
            for alias in node.names:
                if alias.name == "*":
                    continue
                local = alias.asname or alias.name
                direct[local] = mod
                # `from pkg import se2` 里 se2 本身是模块，后面会写
                # se2.angle_diff(...)。不记进 aliases 就匹配不上。
                aliases[local] = alias.name
        elif isinstance(node, ast.Import):
            for alias in node.names:
                mod = alias.name.split(".")[-1]
                aliases[alias.asname or mod] = mod

    for node in ast.walk(tree):
        if isinstance(node, ast.Attribute):
            attrs.add(node.attr)
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Attribute):
            base = func.value
            if isinstance(base, ast.Name):
                calls.add((base.id, func.attr))
            else:
                calls.add((None, func.attr))
        elif isinstance(func, ast.Name):
            calls.add((None, func.id))

    return direct, aliases, calls, attrs


def is_covered(module, qualname, refs):
    """这个符号是否被某个测试文件直接引用。"""
    direct, aliases, calls, attrs = refs
    short = qualname.split(".")[-1]

    # from <module> import <symbol>
    if direct.get(short) == module:
        return True
    # 类方法：from <module> import Cls，然后 Cls.method(...) / obj.method(...)
    # obj.method 里 obj 是局部变量，拿不到类型，退化成"该测试 import 了这个类
    # 且出现过这个属性名"——宽松，但比漏判好
    if "." in qualname:
        cls = qualname.split(".")[0]
        if direct.get(cls) == module:
            if short in attrs:
                return True
            if any(name == short for _, name in calls):
                return True
    # import <module> as m; m.symbol(...)
    for base, name in calls:
        if name != short:
            continue
        if base is None:
            # 裸调用：只要该符号被 import 过就算
            if short in direct:
                return True
            continue
        if aliases.get(base) == module or direct.get(base) == module:
            return True
    return False


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--md", default="")
    args = parser.parse_args()

    lines = []

    def emit(text=""):
        lines.append(text)

    emit("# 单测覆盖矩阵")
    emit()
    emit("由 `scripts/audit_test_coverage.py` 静态分析生成（不跑测试）。")
    emit()
    emit("**怎么读**：`√` = 该测试文件直接 import 或通过模块别名调用了这个符号。"
         "空白 = 没有任何测试文件直接引用它，不代表它是死代码——"
         "通过 Node 或 launch 间接生效的函数也会显示为空白。")
    emit()

    total_syms = 0
    total_uncovered = 0
    all_uncovered = []

    for pkg in PACKAGES:
        src_dir = os.path.join(REPO, pkg, pkg)
        test_dir = os.path.join(REPO, pkg, "test")
        if not os.path.isdir(src_dir):
            continue

        src_files = sorted(
            name for name in os.listdir(src_dir)
            if name.endswith(".py") and name != "__init__.py")
        test_files = sorted(
            name for name in os.listdir(test_dir)
            if name.startswith("test_") and name.endswith(".py")
        ) if os.path.isdir(test_dir) else []

        refs = {}
        for name in test_files:
            refs[name] = test_references(os.path.join(test_dir, name))

        # 收集符号
        symbols = []
        for name in src_files:
            module = name[:-3]
            symbols.extend(source_symbols(os.path.join(src_dir, name), module))

        emit(f"## {pkg}")
        emit()
        emit(f"源码 {len(src_files)} 个模块 / {len(symbols)} 个公共符号，"
             f"测试 {len(test_files)} 个文件。")
        emit()

        if not symbols:
            emit("（无公共符号）")
            emit()
            continue

        # 表头
        short_tests = [name[:-3].replace("test_", "") for name in test_files]
        header = "| 符号 | 类型 | " + " | ".join(short_tests) + " |"
        sep = "|---|---|" + "---|" * len(short_tests)
        emit(header)
        emit(sep)

        uncovered_here = []
        for module, qualname, kind, lineno in symbols:
            marks = []
            hit_any = False
            for name in test_files:
                hit = is_covered(module, qualname, refs[name])
                marks.append("√" if hit else "")
                hit_any = hit_any or hit
            total_syms += 1
            if not hit_any:
                total_uncovered += 1
                uncovered_here.append((module, qualname, kind, lineno))
                all_uncovered.append((pkg, module, qualname, kind, lineno))
            emit(f"| `{qualname}` | {kind} | " + " | ".join(marks) + " |")

        emit()
        if uncovered_here:
            # 分组：ROS 节点类本来就不靠单测；纯函数零覆盖才是真问题
            nodes, data, funcs = [], [], []
            for item in uncovered_here:
                module, qualname, kind, lineno = item
                is_node = (
                    module.endswith("_node")
                    or any(word in qualname for word in
                           ("Node", "Manager", "FakeBase", "Docker", "Planner"))
                )
                if is_node:
                    nodes.append(item)
                elif kind in ("class", "method"):
                    data.append(item)
                else:
                    funcs.append(item)

            emit(f"**本包零直接覆盖的符号 {len(uncovered_here)} 个**，分三类：")
            emit()
            if funcs:
                emit(f"① **纯函数 {len(funcs)} 个——这类最该补测试**：")
                emit()
                for module, qualname, kind, lineno in funcs:
                    emit(f"- `{module}.py:{lineno}` `{qualname}`")
                emit()
            if data:
                emit(f"② 数据类/方法 {len(data)} 个（多半由上层返回后被间接使用，"
                     f"不是没人管）：")
                emit()
                for module, qualname, kind, lineno in data:
                    emit(f"- `{module}.py:{lineno}` `{qualname}`")
                emit()
            if nodes:
                emit(f"③ ROS 节点类 {len(nodes)} 个（本来就不靠单测，"
                     f"由冒烟脚本覆盖）：")
                emit()
                for module, qualname, kind, lineno in nodes:
                    emit(f"- `{module}.py:{lineno}` `{qualname}`")
                emit()
        else:
            emit("**本包所有公共符号都有测试直接引用。**")
            emit()

    emit("---")
    emit()
    emit(f"合计公共符号 **{total_syms}** 个，其中 **{total_uncovered}** 个"
         f"（{total_uncovered / max(total_syms, 1) * 100:.0f}%）没有任何测试文件直接引用。")
    emit()
    emit("## 判读建议")
    emit()
    emit("不要把这些空白格当成\"必须补测试\"。先分三类：")
    emit()
    emit("1. **纯 IO / ROS 接线**（`*_node.py`、`mission_manager`、`node.py` 的"
         "回调注册）：本来就不适合单测，靠冒烟脚本覆盖。空白是正常的。")
    emit("2. **被上层间接调用的纯函数**：例如 `taskmap_io` 被 `mission_logic` 调，"
         "只测 `mission_logic` 时它显示空白，但逻辑确实跑了。")
    emit("3. **真正的业务逻辑却零引用**：这类要补。")
    emit()

    text = "\n".join(lines)
    if args.md:
        out = args.md if os.path.isabs(args.md) else os.path.join(REPO, args.md)
        with open(out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
        print(f"报告已写入 {out}：{total_syms} 个符号，{total_uncovered} 个零直接覆盖")
    else:
        print(text)


if __name__ == "__main__":
    main()
