"""``config/targetperception.yaml`` 与 ``node.py`` ``_PARAMS`` 一致性检查。"""
import ast
import os
import sys

import pytest

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
NODE_SRC = os.path.join(PKG_ROOT, "ranger_mini_v3_targetperception", "node.py")
YAML_PATH = os.path.join(PKG_ROOT, "config", "targetperception.yaml")
RCLPY_OWNED = {"use_sim_time"}


def params_from_source(path):
    with open(path, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and any(
            isinstance(t, ast.Name) and t.id == "_PARAMS" for t in node.targets
        ):
            result = {}
            for element in node.value.elts:
                key, value = element.elts
                result[key.value] = ast.literal_eval(value)
            return result
    raise AssertionError(f"{path} 找不到 _PARAMS")


def test_targetperception_yaml_matches_code_defaults():
    yaml = pytest.importorskip("yaml")
    defaults = params_from_source(NODE_SRC)
    with open(YAML_PATH, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    block = data["targetperception_node"]["ros__parameters"]
    extra = set(block) - set(defaults) - RCLPY_OWNED
    missing = set(defaults) - set(block)
    assert not extra, f"多余参数: {sorted(extra)}"
    assert not missing, f"缺失参数: {sorted(missing)}"
    for key, expected in defaults.items():
        actual = block[key]
        if isinstance(expected, bool) or isinstance(actual, bool):
            assert bool(actual) == bool(expected), f"{key}: {actual} != {expected}"
        elif isinstance(expected, (int, float)):
            assert float(actual) == pytest.approx(float(expected)), f"{key}: {actual} != {expected}"
        else:
            assert str(actual) == str(expected), f"{key}: {actual} != {expected}"


def _on_cloud_lookup_calls():
    """返回 ``_on_cloud`` 里所有 ``self._lookup_mat44(...)`` 调用的 AST 节点。"""
    with open(NODE_SRC, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    calls = []
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_on_cloud":
            for sub in ast.walk(node):
                if (isinstance(sub, ast.Call)
                        and isinstance(sub.func, ast.Attribute)
                        and sub.func.attr == "_lookup_mat44"):
                    calls.append(sub)
    return calls


def test_on_cloud_queries_tf_at_cloud_stamp():
    """派工单 #9-1：点云变换必须按 msg.header.stamp 查 TF，而不是最新 TF。

    旧实现用 ``Time()``（最新 TF）变换点云，点云比 TF 早 0.05~0.09 s
    （103 帧离线实锤），0.2 m/s 下整帧被带偏约 2 cm。这里做静态检查：
    ``_on_cloud`` 里的每次 ``_lookup_mat44`` 都必须带第三个（时间戳）实参，
    且参数表里必须有 ``tf_use_msg_stamp`` 开关。
    """
    calls = _on_cloud_lookup_calls()
    assert len(calls) >= 2, "未找到 _on_cloud 里的 _lookup_mat44 调用"
    for call in calls:
        assert len(call.args) >= 3, (
            "点云 TF 查询未传时间戳实参（仍在用最新 TF）：line %d" % call.lineno)
        assert not (isinstance(call.args[2], ast.Constant)
                    and call.args[2].value is None), (
            "点云 TF 查询的时间戳实参是 None：line %d" % call.lineno)

    defaults = params_from_source(NODE_SRC)
    assert "tf_use_msg_stamp" in defaults
    assert defaults["tf_use_msg_stamp"] is True


def test_node_declares_support_prior_interface():
    """派工单 #11 第二段：节点必须订阅可选 latched 支撑外廓先验话题。

    既有 ``.msg`` 一律不动，支撑先验走**新增**的 ``TargetSupportPrior``；
    未声明支撑的任务不发该话题，感知侧 100% 走原有拟合路径。
    """
    defaults = params_from_source(NODE_SRC)
    assert defaults.get("support_prior_topic") == "/target_support_prior"
    assert defaults.get("support_path_enable") is True
    for key in ("support_near_window_m", "support_c_range_m", "support_roi_extra_m",
                "support_low_speed_v", "support_low_speed_w",
                "support_lock_hold_gate_m"):
        assert key in defaults, f"缺少支撑路径参数 {key}"

    with open(NODE_SRC, "r", encoding="utf-8") as handle:
        src = handle.read()
    assert "TargetSupportPrior" in src
    assert "def _on_support_prior" in src
    assert "support_speed_ok" in src


def test_lookup_mat44_falls_back_to_latest_tf():
    """按时间戳查失败时必须回退到最新 TF，避免偶发外推异常导致整帧被丢。"""
    with open(NODE_SRC, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    fn = None
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef) and node.name == "_lookup_mat44":
            fn = node
            break
    assert fn is not None, "找不到 _lookup_mat44"

    has_latest = any(
        isinstance(sub, ast.Call) and isinstance(sub.func, ast.Name)
        and sub.func.id == "Time" and not sub.args
        for sub in ast.walk(fn)
    )
    assert has_latest, "回退路径里没有最新 TF 查询 Time()"
    handlers = [
        h for sub in ast.walk(fn) if isinstance(sub, ast.ExceptHandler)
        for h in ([sub.type] if sub.type is not None else [])
    ]
    names = set()
    for h in handlers:
        if isinstance(h, ast.Name):
            names.add(h.id)
        elif isinstance(h, ast.Tuple):
            names.update(e.id for e in h.elts if isinstance(e, ast.Name))
    assert "TransformException" in names, "回退路径必须捕获 TransformException"
