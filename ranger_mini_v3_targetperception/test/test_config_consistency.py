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
