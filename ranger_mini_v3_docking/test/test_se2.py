"""SE(2) 位姿运算单测。"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking import se2  # noqa: E402


def test_wrap_angle_range():
    assert se2.wrap_angle(0.0) == 0.0
    assert abs(se2.wrap_angle(math.pi) - math.pi) < 1e-12
    assert abs(se2.wrap_angle(-math.pi) - math.pi) < 1e-12
    assert abs(se2.wrap_angle(3.0 * math.pi) - math.pi) < 1e-12
    assert abs(se2.wrap_angle(2.0 * math.pi)) < 1e-12
    assert abs(se2.wrap_angle(-2.0 * math.pi)) < 1e-12
    for a in np.linspace(-20.0, 20.0, 101):
        w = se2.wrap_angle(float(a))
        assert -math.pi < w <= math.pi
        assert abs(se2.angle_diff(float(a), w)) < 1e-9


def test_angle_diff_wraps_across_pi():
    assert abs(se2.angle_diff(0.1, -0.1) - 0.2) < 1e-12
    # 跨 ±pi 的短角差
    assert abs(se2.angle_diff(math.pi - 0.1, -math.pi + 0.1) + 0.2) < 1e-9
    assert abs(se2.angle_diff(-math.pi + 0.1, math.pi - 0.1) - 0.2) < 1e-9


def test_compose_known_values():
    a = np.array([1.0, 0.0, math.pi / 2.0])
    b = np.array([1.0, 0.0, 0.0])
    c = se2.compose(a, b)
    assert np.allclose(c, [1.0, 1.0, math.pi / 2.0], atol=1e-12)


def test_inverse_and_relative_identity():
    a = np.array([1.2, -0.7, 0.4])
    b = np.array([-0.3, 0.9, -2.1])
    ident = se2.compose(se2.inverse(a), a)
    assert np.allclose(ident, [0.0, 0.0, 0.0], atol=1e-12)
    rel = se2.relative(a, b)
    back = se2.compose(a, rel)
    assert np.allclose(back, b, atol=1e-12)
    assert abs(se2.distance(a, b) - np.hypot(a[0] - b[0], a[1] - b[1])) < 1e-12


def test_yaw_error_and_transform_point():
    assert abs(se2.yaw_error([0, 0, 0.5], [0, 0, -2.8]) - 3.3 + 2 * math.pi) < 1e-9
    p = se2.transform_point([1.0, 2.0, math.pi / 2.0], [1.0, 0.0])
    assert np.allclose(p, [1.0, 3.0], atol=1e-12)


def test_matrix_roundtrip():
    for pose in ([0, 0, 0], [1.5, -2.0, 0.7], [-3.0, 4.0, -2.9]):
        m = se2.pose_to_matrix(pose)
        assert m.shape == (3, 3)
        assert np.allclose(m[2], [0, 0, 1])
        out = se2.matrix_to_pose(m)
        assert np.allclose(out, se2.as_pose(pose), atol=1e-12)
