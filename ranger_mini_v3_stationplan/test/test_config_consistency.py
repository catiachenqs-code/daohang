"""``config/stationplan.yaml`` 与 ``config.PARAM_DEFAULTS`` 的一致性检查。

yaml 里的键名拼错、或代码新增参数却忘了写进 yaml，ROS 只会静默忽略，
跑起来没人报错。这里把这类漂移变成测试失败。
"""
import os

import pytest

from ranger_mini_v3_stationplan.config import PARAM_DEFAULTS

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
YAML_PATH = os.path.join(PKG_ROOT, "config", "stationplan.yaml")


@pytest.fixture(scope="module")
def yaml_params():
    yaml = pytest.importorskip("yaml")
    with open(YAML_PATH, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    return data["stationplan_node"]["ros__parameters"]


def test_no_unknown_keys(yaml_params):
    extra = set(yaml_params) - set(PARAM_DEFAULTS)
    assert not extra, "yaml 里有代码不认识的键（会被静默忽略）：%s" % sorted(extra)


def test_no_missing_keys(yaml_params):
    missing = set(PARAM_DEFAULTS) - set(yaml_params)
    assert not missing, "yaml 缺少代码里声明的参数：%s" % sorted(missing)


def test_values_match(yaml_params):
    for key, expected in PARAM_DEFAULTS.items():
        actual = yaml_params[key]
        if isinstance(expected, bool):
            assert bool(actual) == expected, "%s: yaml=%r code=%r" % (
                key, actual, expected)
        elif isinstance(expected, (int, float)):
            assert float(actual) == pytest.approx(float(expected)), (
                "%s: yaml=%r code=%r" % (key, actual, expected))
        else:
            assert str(actual) == str(expected), "%s: yaml=%r code=%r" % (
                key, actual, expected)


def test_map_yaml_default_is_empty(yaml_params):
    """默认不加载静态图：规划器在无栅格时按全自由处理，行为与旧版一致。"""
    assert yaml_params["map_yaml"] == ""
    assert yaml_params["costmap_topic"] == ""
