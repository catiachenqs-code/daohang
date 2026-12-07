"""targetperception.se2 单元测试：SE(2) 群运算、四元数与 3D 齐次变换。"""
import math

import numpy as np
import pytest

from ranger_mini_v3_targetperception.se2 import (
    angle_diff,
    between_se2,
    compose_se2,
    invert_se2,
    quat_to_matrix,
    quat_to_yaw,
    transform_points_3d,
    transform_to_matrix44,
    wrap_angle,
    yaw_to_quat,
)


def test_wrap_angle_and_angle_diff():
    assert wrap_angle(0.0) == pytest.approx(0.0)
    assert wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert wrap_angle(3.0 * math.pi) == pytest.approx(math.pi)
    assert angle_diff(0.1, -0.1) == pytest.approx(0.2)
    assert angle_diff(-math.pi + 0.1, math.pi - 0.1) == pytest.approx(0.2)


def test_se2_group_identities():
    a = (1.5, -2.3, 0.75)
    b = (-0.4, 0.9, -1.20)
    ident = compose_se2(a, invert_se2(a))
    assert ident == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)

    rel = between_se2(a, b)
    recovered = compose_se2(a, rel)
    assert recovered == pytest.approx(b, abs=1e-12)


def test_quaternion_yaw_and_matrix():
    for yaw in (-2.7, -math.pi / 2.0, 0.0, 0.8, math.pi):
        qx, qy, qz, qw = yaw_to_quat(yaw)
        assert quat_to_yaw(qx, qy, qz, qw) == pytest.approx(wrap_angle(yaw))
        rot = quat_to_matrix(qx, qy, qz, qw)
        np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-12)
        assert np.linalg.det(rot) == pytest.approx(1.0)

    # 非单位四元数自动归一化
    qx, qy, qz, qw = yaw_to_quat(0.5)
    assert quat_to_yaw(2 * qx, 2 * qy, 2 * qz, 2 * qw) == pytest.approx(0.5)

    with pytest.raises(ValueError, match="四元数"):
        quat_to_yaw(0.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError, match="四元数"):
        quat_to_matrix(0.0, 0.0, 0.0, 0.0)


def test_transform_to_matrix44_and_points_3d():
    qx, qy, qz, qw = yaw_to_quat(math.pi / 2.0)
    mat = transform_to_matrix44(1.0, 2.0, 0.5, qx, qy, qz, qw)
    assert mat.shape == (4, 4)

    pts = np.array([[1.0, 0.0, 0.2], [0.0, 1.0, -0.2]])
    out = transform_points_3d(pts, mat)
    expected = np.array([[1.0, 3.0, 0.7], [0.0, 2.0, 0.3]])
    np.testing.assert_allclose(out, expected, atol=1e-12)

    empty = transform_points_3d(np.empty((0, 3)), mat)
    assert empty.shape == (0, 3)
