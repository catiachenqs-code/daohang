"""参数文件与代码默认值的一致性检查。

``config/*.yaml`` 会装进 ``share/`` 并被节点用 ``--params-file`` 加载。
如果 yaml 里的键名拼错、或代码新加了参数却忘了写进 yaml，ROS 只会**静默
忽略**——参数取代码默认值，跑起来没人报错。本文件把这类漂移变成测试失败。

用 ``ast`` 解析 ``_PARAMS`` 而不是 import 节点模块（后者需要 rclpy）。
"""
import ast
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
NODE_SRC = os.path.join(PKG_ROOT, "ranger_mini_v3_docking", "node.py")
TAG_NODE_SRC = os.path.join(PKG_ROOT, "ranger_mini_v3_docking",
                            "apriltag_pose_node.py")
DOCKING_YAML = os.path.join(PKG_ROOT, "config", "docking.yaml")
DOCKING_L2_YAML = os.path.join(PKG_ROOT, "config", "docking_l2.yaml")
TAG_YAML = os.path.join(PKG_ROOT, "config", "apriltag_pose.yaml")

# rclpy 自己声明的参数，不出现在 _PARAMS 里
RCLPY_OWNED = {"use_sim_time"}


def params_from_source(path):
    """从源码里取 ``_PARAMS`` 列表 -> dict（不 import）。"""
    with open(path, "r", encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    for node in ast.walk(tree):
        if not isinstance(node, ast.Assign):
            continue
        if not any(isinstance(t, ast.Name) and t.id == "_PARAMS"
                   for t in node.targets):
            continue
        result = {}
        for element in node.value.elts:
            key, value = element.elts
            result[key.value] = ast.literal_eval(value)
        return result
    raise AssertionError("%s 里找不到 _PARAMS" % path)


def node_block(path, node_name):
    """读 yaml 的 ``<node_name>.ros__parameters`` 段。"""
    yaml = pytest.importorskip("yaml")
    with open(path, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    assert node_name in data, "yaml 缺少 %s 段" % node_name
    block = data[node_name].get("ros__parameters")
    assert isinstance(block, dict), "yaml 缺少 ros__parameters"
    return block


def _compare(defaults, yaml_block, source_name):
    declared = {k: v for k, v in defaults.items() if k not in RCLPY_OWNED}
    extra = set(yaml_block) - set(declared) - RCLPY_OWNED
    assert not extra, "%s 里有代码不认识的键（会被静默忽略）：%s" % (
        source_name, sorted(extra))
    missing = set(declared) - set(yaml_block)
    assert not missing, "%s 缺少代码里声明的参数：%s" % (
        source_name, sorted(missing))
    for key, expected in declared.items():
        actual = yaml_block[key]
        if isinstance(expected, bool) or isinstance(actual, bool):
            assert bool(actual) == bool(expected), (
                "%s.%s 类型/取值不一致：yaml=%r code=%r"
                % (source_name, key, actual, expected))
        elif isinstance(expected, (int, float)):
            assert float(actual) == pytest.approx(float(expected)), (
                "%s.%s 取值不一致：yaml=%r code=%r"
                % (source_name, key, actual, expected))
        else:
            assert str(actual) == str(expected), (
                "%s.%s 取值不一致：yaml=%r code=%r"
                % (source_name, key, actual, expected))


def test_docking_yaml_matches_code_defaults():
    _compare(params_from_source(NODE_SRC),
             node_block(DOCKING_YAML, "docking_node"), "docking.yaml")


def test_apriltag_yaml_matches_code_defaults():
    _compare(params_from_source(TAG_NODE_SRC),
             node_block(TAG_YAML, "apriltag_pose_node"), "apriltag_pose.yaml")


def test_docking_l2_yaml_keys_match_code():
    defaults = {k: v for k, v in params_from_source(NODE_SRC).items()
                if k not in RCLPY_OWNED}
    yaml_block = node_block(DOCKING_L2_YAML, "docking_node")
    extra = set(yaml_block) - set(defaults) - RCLPY_OWNED
    missing = set(defaults) - set(yaml_block)
    assert not extra, f"docking_l2.yaml 多余键: {sorted(extra)}"
    assert not missing, f"docking_l2.yaml 缺失键: {sorted(missing)}"
    assert yaml_block["relative_pose_topic"] == "/docking/relative_pose"
    assert yaml_block["pose_frame"] == "target"
    assert yaml_block["cmd_vel_topic"] == "/cmd_vel_raw"


def test_relative_source_disabled_by_default():
    """默认不订阅相对位姿：空话题是"行为与只跑 TF 一致"的前提。"""
    defaults = params_from_source(NODE_SRC)
    assert defaults["relative_pose_topic"] == ""
    assert defaults["relative_priority_gain"] > 1.0
    assert defaults["tf_var_xy"] > defaults["relative_var_xy_default"], (
        "AMCL 先验方差应大于相对源先验，否则加权方向反了")
