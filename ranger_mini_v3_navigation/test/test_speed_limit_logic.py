"""速度限幅纯逻辑测试。"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_navigation.speed_limit_logic import (  # noqa: E402
    clamp_scale, scale_twist)


def test_clamp_bounds():
    assert clamp_scale(0.5) == 0.5
    assert clamp_scale(0.0) == 0.2
    assert clamp_scale(9.0) == 1.0
    assert clamp_scale(-1.0) == 0.2


def test_clamp_invalid_falls_back_to_one():
    assert clamp_scale(None) == 1.0
    assert clamp_scale("bad") == 1.0
    assert clamp_scale(float("nan")) == 1.0


def test_scale_twist():
    lin, ang = scale_twist(0.3, 0.4, 0.5)
    assert abs(lin - 0.15) < 1e-9
    assert abs(ang - 0.2) < 1e-9


def test_scale_clamped_in_twist():
    lin, ang = scale_twist(1.0, -1.0, 10.0)
    assert (lin, ang) == (1.0, -1.0)
