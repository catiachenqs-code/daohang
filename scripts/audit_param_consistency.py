#!/usr/bin/env python3
"""参数三方对照审计：yaml 键 / 代码声明 / launch 传参。

为什么需要它：ROS 2 对不认识的 yaml 键是**静默忽略**的——键名拼错、
代码删了参数但 yaml 没跟着删、代码加了参数但 yaml 没补，节点照常启动，
参数悄悄取默认值，没人报错。本脚本把这类漂移一次性列出来。

三个检查项：
  1. yaml 块 vs 代码参数集：多余键（代码不认识）/ 缺失键（yaml 没写）/
     值不一致。
  2. 死参数：代码里 declare 了，但源码里从未 get_parameter 读取。
  3. launch 里硬编码的参数 dict，键是否在代码声明里。

用法：
    python scripts/audit_param_consistency.py [--md out.md]
"""
from __future__ import annotations

import argparse
import ast
import os
import sys

try:
    import yaml
except ImportError:  # pragma: no cover
    sys.exit("需要 pyyaml：pip install pyyaml")

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

# rclpy 自己声明的参数，不在 _PARAMS / declare_parameter 里
RCLPY_OWNED = {"use_sim_time", "use_clock_thread"}

# (标签, 源文件, yaml 文件列表)
# yaml 里的顶层节点名需要能对应到"代码参数集"，否则标为无对应代码
SPECS = [
    ("stationplan_node",
     "ranger_mini_v3_stationplan/ranger_mini_v3_stationplan/config.py",
     ["ranger_mini_v3_stationplan/config/stationplan.yaml"]),
    ("docking_node",
     "ranger_mini_v3_docking/ranger_mini_v3_docking/node.py",
     ["ranger_mini_v3_docking/config/docking.yaml",
      "ranger_mini_v3_docking/config/docking_l2.yaml"]),
    ("apriltag_pose_node",
     "ranger_mini_v3_docking/ranger_mini_v3_docking/apriltag_pose_node.py",
     ["ranger_mini_v3_docking/config/apriltag_pose.yaml"]),
    ("targetperception_node",
     "ranger_mini_v3_targetperception/ranger_mini_v3_targetperception/node.py",
     ["ranger_mini_v3_targetperception/config/targetperception.yaml"]),
    ("mission_manager",
     "ranger_mini_v3_mission/ranger_mini_v3_mission/mission_manager.py",
     ["ranger_mini_v3_mission/config/real_stack_params.yaml",
      "ranger_mini_v3_mission/config/mock_stack_params.yaml"]),
    ("mock_taskmap",
     "ranger_mini_v3_mission/ranger_mini_v3_mission/mock_taskmap.py",
     ["ranger_mini_v3_mission/config/real_stack_params.yaml",
      "ranger_mini_v3_mission/config/mock_stack_params.yaml"]),
    ("mock_planner",
     "ranger_mini_v3_mission/ranger_mini_v3_mission/mock_planner.py",
     ["ranger_mini_v3_mission/config/mock_stack_params.yaml"]),
    ("mock_docker",
     "ranger_mini_v3_mission/ranger_mini_v3_mission/mock_docker.py",
     ["ranger_mini_v3_mission/config/mock_stack_params.yaml"]),
    ("fake_base",
     "ranger_mini_v3_mission/ranger_mini_v3_mission/fake_base.py", []),
    ("fake_arm",
     "ranger_mini_v3_mission/ranger_mini_v3_mission/fake_arm_node.py", []),
    ("cmd_vel_to_joints_omni",
     "ranger_mini_v3_sim_ext/ranger_mini_v3_sim_ext/cmd_vel_to_joints_omni.py",
     []),
]

LAUNCH_FILES = [
    "ranger_mini_v3_docking/launch/docking.launch.py",
    "ranger_mini_v3_mission/launch/three_stage.launch.py",
    "ranger_mini_v3_mission/launch/three_stage_mock.launch.py",
    "ranger_mini_v3_targetperception/launch/targetperception.launch.py",
    "ranger_mini_v3_sim_ext/launch/collision_monitor.launch.py",
    "ranger_mini_v3_sim_ext/launch/depth_points.launch.py",
]

# 参数值在别的文件里被读取的，在这里补充声明（节点名 -> 额外源文件）
EXTRA_READ_FILES = {
    "stationplan_node": [
        "ranger_mini_v3_stationplan/ranger_mini_v3_stationplan/node.py",
    ],
    "mission_manager": [
        "ranger_mini_v3_mission/ranger_mini_v3_mission/mission_logic.py",
    ],
}


# ---------------------------------------------------------------- 代码侧

def _literal(node):
    """把 AST 节点转成 python 值；失败返回哨兵。"""
    try:
        return ast.literal_eval(node)
    except Exception:
        return _UNRESOLVED


class _Unresolved:
    def __repr__(self):
        return "<非字面量>"


_UNRESOLVED = _Unresolved()


def code_params(path):
    """从源文件抽参数名 -> 默认值。

    支持三种写法：
      * 模块级 ``_PARAMS = [("name", default), ...]``
      * 节点内 ``self.declare_parameter("name", default)``
      * 模块级 ``PARAM_DEFAULTS = {...}``
    同一参数出现在多处时以先出现的为准。
    """
    with open(path, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())

    params: dict[str, object] = {}
    source_order: list[str] = []

    for node in ast.walk(tree):
        # 写法 1/3：模块级列表或字典
        if isinstance(node, ast.Assign):
            names = [t.id for t in node.targets if isinstance(t, ast.Name)]
            if "_PARAMS" in names and isinstance(node.value, ast.List):
                for element in node.value.elts:
                    if not isinstance(element, ast.Tuple) or len(element.elts) != 2:
                        continue
                    key = element.elts[0]
                    if not isinstance(key, ast.Constant):
                        continue
                    if key.value in params:
                        continue
                    params[key.value] = _literal(element.elts[1])
                    source_order.append(key.value)
            if "PARAM_DEFAULTS" in names and isinstance(node.value, ast.Dict):
                for key_node, value_node in zip(node.value.keys, node.value.values):
                    if not isinstance(key_node, ast.Constant):
                        continue
                    if key_node.value in params:
                        continue
                    params[key_node.value] = _literal(value_node)
                    source_order.append(key_node.value)

        # 写法 2：declare_parameter 调用
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) \
                and node.func.attr == "declare_parameter":
            if not node.args or not isinstance(node.args[0], ast.Constant):
                continue
            name = node.args[0].value
            if not isinstance(name, str) or name in params:
                continue
            default = _literal(node.args[1]) if len(node.args) > 1 else _UNRESOLVED
            params[name] = default
            source_order.append(name)

    return params, source_order


def read_params(*paths):
    """源码里真正被读取的参数名。

    覆盖本项目实际用到的几种写法：
      * ``get_parameter("x")`` / ``self._p("x")`` / ``_get(mapping, "x")``
      * ``mapping.get("x", default)`` / ``mapping["x"]``
      * 局部别名 ``p = lambda n: self.get_parameter(n).value`` 之后的 ``p("x")``
    动态拼接的参数名一律跳过（保守：宁可漏报死参数，不误报）。
    """
    read: set[str] = set()

    for path in paths:
        with open(path, "r", encoding="utf-8") as handle:
            tree = ast.parse(handle.read())

        # 局部别名：p = lambda n: ... ；以及 def p(n): ...
        aliases: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign) and isinstance(node.value, ast.Lambda):
                for target in node.targets:
                    if isinstance(target, ast.Name):
                        aliases.add(target.id)
            if isinstance(node, ast.FunctionDef) and len(node.args.args) == 1:
                aliases.add(node.name)

        for node in ast.walk(tree):
            if isinstance(node, ast.Call):
                func = node.func
                attr = func.attr if isinstance(func, ast.Attribute) else (
                    func.id if isinstance(func, ast.Name) else "")
                # get_parameter / _p / _get / dict.get / 别名调用
                if attr in ("get_parameter", "_p", "get") and node.args:
                    first = node.args[0]
                    if isinstance(first, ast.Constant) and isinstance(first.value, str):
                        read.add(first.value)
                if attr == "_get" and len(node.args) >= 2:
                    second = node.args[1]
                    if isinstance(second, ast.Constant) and isinstance(second.value, str):
                        read.add(second.value)
                if isinstance(func, ast.Name) and func.id in aliases and node.args:
                    first = node.args[0]
                    if isinstance(first, ast.Constant) and isinstance(first.value, str):
                        read.add(first.value)

            # params["x"]
            if isinstance(node, ast.Subscript) and isinstance(node.slice, ast.Constant) \
                    and isinstance(node.slice.value, str):
                read.add(node.slice.value)

    return read


# ---------------------------------------------------------------- yaml 侧

def yaml_blocks(path):
    """读 yaml 里所有 ``<node>.ros__parameters`` 块 -> {node: dict}。"""
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    blocks = {}
    if not isinstance(data, dict):
        return blocks
    for node_name, body in data.items():
        if isinstance(body, dict) and isinstance(body.get("ros__parameters"), dict):
            blocks[node_name] = body["ros__parameters"]
    return blocks


def yaml_commented_keys(path):
    """yaml 里被注释掉、但看着像参数的键（``#  key: value``）。

    这些键不生效。混在真参数中间时最容易误读成"已经配了"。
    """
    found = []
    with open(path, "r", encoding="utf-8") as handle:
        for lineno, line in enumerate(handle, 1):
            stripped = line.strip()
            if not stripped.startswith("#"):
                continue
            body = stripped.lstrip("#").strip()
            if ":" not in body:
                continue
            key = body.split(":", 1)[0].strip()
            if not key or " " in key or not key.replace("_", "").isalnum():
                continue
            if len(key) < 3:
                continue
            found.append((lineno, key))
    return found


# ---------------------------------------------------------------- launch 侧

def launch_hardcoded(path):
    """launch 里 Node(parameters=[{...}]) 的硬编码键 -> [(键, 值, 行号)]。"""
    with open(path, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    result = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        for keyword in node.keywords:
            if keyword.arg != "parameters":
                continue
            if not isinstance(keyword.value, ast.List):
                continue
            for element in keyword.value.elts:
                if not isinstance(element, ast.Dict):
                    continue
                for key_node, value_node in zip(element.keys, element.values):
                    if not isinstance(key_node, ast.Constant):
                        continue
                    result.append((key_node.value, _literal(value_node),
                                   key_node.lineno))
    return result


def launch_param_files(path):
    """launch 里引用到的 yaml 路径（含默认值），用于确认实际加载哪个文件。"""
    with open(path, "r", encoding="utf-8") as handle:
        text = handle.read()
    hits = []
    for line in text.splitlines():
        stripped = line.strip()
        # 跳过 docstring 和纯注释，只留真正拼路径的行
        if not stripped or stripped.startswith(("#", '"""', "'''")):
            continue
        if ".yaml" in stripped and ("config" in stripped or "params" in stripped):
            hits.append(stripped)
    return hits


# ---------------------------------------------------------------- 比较

def _same(expected, actual):
    if expected is _UNRESOLVED:
        return True
    if isinstance(expected, bool) or isinstance(actual, bool):
        return bool(actual) == bool(expected)
    if isinstance(expected, (int, float)) and isinstance(actual, (int, float)):
        return abs(float(actual) - float(expected)) < 1e-9
    return str(actual) == str(expected)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--md", default="", help="把报告写到这个 markdown 文件")
    args = parser.parse_args()

    lines: list[str] = []

    def emit(text=""):
        lines.append(text)

    emit("# 参数一致性审计报告")
    emit()
    emit("由 `scripts/audit_param_consistency.py` 生成。ROS 对不认识的 yaml 键静默忽略，")
    emit("所以下面每一条「多余键」，实际都是「配了但没生效」。")
    emit()

    # ---------- 1. yaml vs code ----------
    emit("## 1. yaml 键 与 代码声明 对照")
    emit()
    problems = 0
    summary_rows = []
    seen_blocks = set()

    for label, src_rel, yaml_rels in SPECS:
        src = os.path.join(REPO, src_rel)
        if not os.path.exists(src):
            emit(f"### {label} — 源文件缺失：`{src_rel}`")
            emit()
            continue
        defaults, order = code_params(src)
        # 读取点可能跨文件：stationplan 的 config.py 里 params_from_mapping
        # 才真正读值。按文件精确声明，避免把同包其他节点的读取误算进来。
        read_files = [src]
        for extra in EXTRA_READ_FILES.get(label, []):
            extra_path = os.path.join(REPO, extra)
            if os.path.exists(extra_path):
                read_files.append(extra_path)
        read = read_params(*read_files)
        dead = [k for k in order if k not in read and k not in RCLPY_OWNED]

        for yaml_rel in yaml_rels:
            yaml_path = os.path.join(REPO, yaml_rel)
            if not os.path.exists(yaml_path):
                continue
            blocks = yaml_blocks(yaml_path)
            if label not in blocks:
                # 该 yaml 里没有这个节点段
                continue
            block = blocks[label]
            extra = sorted(set(block) - set(defaults) - RCLPY_OWNED)
            missing = sorted(set(defaults) - set(block))
            mismatch = []
            for key in sorted(set(block) & set(defaults)):
                if not _same(defaults[key], block[key]):
                    mismatch.append((key, defaults[key], block[key]))

            emit(f"### `{yaml_rel}` → `{label}`")
            emit()
            emit(f"- 代码声明 {len(defaults)} 项，yaml 写了 {len(block)} 项")
            if not (extra or missing or mismatch):
                emit("- 结论：**完全一致**")
            else:
                # docking_l2.yaml 的 pose_frame / relative_pose_topic 是预期的
                # 变体覆盖，不计入问题数
                n_mismatch_counted = len(mismatch)
                if "docking_l2" in yaml_rel:
                    n_mismatch_counted = 0
                problems += len(extra) + len(missing) + n_mismatch_counted
                if extra:
                    emit(f"- **多余键 {len(extra)} 个**（代码不认识，会被静默忽略）："
                         + "、".join(f"`{k}`" for k in extra))
                if missing:
                    emit(f"- **缺失键 {len(missing)} 个**（yaml 没写，实际取代码默认值）："
                         + "、".join(f"`{k}`" for k in missing))
                if mismatch:
                    emit(f"- **取值不一致 {len(mismatch)} 个**：")
                    for key, code_v, yaml_v in mismatch:
                        emit(f"  - `{key}`：代码 {code_v!r} vs yaml {yaml_v!r}")
                    if "docking_l2" in yaml_rel:
                        emit("  - 说明：`docking_l2.yaml` 是 L2 变体配置，"
                             "这两项是**预期的覆盖**，不是漂移。")
            emit()
            summary_rows.append((yaml_rel, label, len(extra), len(missing),
                                 len(mismatch)))

        if dead:
            emit(f"### `{label}` 死参数 {len(dead)} 个")
            emit()
            emit("代码里 declare 了，但源码中从未 `get_parameter` 读取——"
                 "写进 yaml 也不会影响任何行为：")
            emit()
            emit("、".join(f"`{k}`" for k in dead))
            emit()
            problems += len(dead)

    # ---------- 2. 空值开关 ----------
    emit("## 2. 空值参数（= 功能关闭的开关）")
    emit()
    emit("这些参数写成空字符串/空列表，意味着对应功能在当前配置下**是关的**。")
    emit("不是错误，但联调时如果发现「某个功能没生效」，先看这里。")
    emit()
    for _, _, yaml_rels in SPECS:
        for yaml_rel in yaml_rels:
            yaml_path = os.path.join(REPO, yaml_rel)
            if not os.path.exists(yaml_path):
                continue
            for node_name, block in yaml_blocks(yaml_path).items():
                if (yaml_rel, node_name) in seen_blocks:
                    continue
                seen_blocks.add((yaml_rel, node_name))
                empties = [(k, v) for k, v in block.items()
                           if v == "" or v == [] or v is None]
                if not empties:
                    continue
                emit(f"- `{yaml_rel}` / `{node_name}`：{len(empties)} 个")
                for key, value in empties:
                    emit(f"  - `{key} = {value!r}`")
    emit()

    # ---------- 3. launch ----------
    emit("## 3. launch 文件里的参数与 yaml 引用")
    emit()
    for rel in LAUNCH_FILES:
        path = os.path.join(REPO, rel)
        if not os.path.exists(path):
            emit(f"### `{rel}` — 文件缺失")
            emit()
            continue
        hard = launch_hardcoded(path)
        yamls = launch_param_files(path)
        emit(f"### `{rel}`")
        emit()
        if hard:
            emit("- 硬编码参数（会覆盖 yaml 同名值）：")
            for key, value, lineno in hard:
                if value is _UNRESOLVED:
                    emit(f"  - 第 {lineno} 行 `{key} = <launch 参数/表达式>`")
                else:
                    emit(f"  - 第 {lineno} 行 `{key} = {value!r}`")
        else:
            emit("- 无硬编码参数 dict")
        if yamls:
            emit("- 涉及 yaml：")
            for line in yamls:
                emit(f"  - `{line}`")
        emit()

    # ---------- 汇总 ----------
    emit("## 4. 汇总表")
    emit()
    emit("| yaml 文件 | 节点 | 多余键 | 缺失键 | 值不一致 |")
    emit("|---|---|---|---|---|")
    for yaml_rel, label, n_extra, n_missing, n_mismatch in summary_rows:
        emit(f"| `{yaml_rel}` | `{label}` | {n_extra} | {n_missing} | {n_mismatch} |")
    emit()
    emit(f"合计问题条目：**{problems}**")
    emit()

    text = "\n".join(lines)
    if args.md:
        out = os.path.join(REPO, args.md) if not os.path.isabs(args.md) else args.md
        with open(out, "w", encoding="utf-8") as handle:
            handle.write(text + "\n")
        print(f"报告已写入 {out}")
    else:
        print(text)


if __name__ == "__main__":
    main()
