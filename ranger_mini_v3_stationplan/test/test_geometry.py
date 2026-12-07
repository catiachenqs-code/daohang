"""SE(2) 几何与角度回绕测试。"""
import math

import pytest

from ranger_mini_v3_stationplan.geometry import (Pose2D, abs_angle_diff,
                                                 angle_diff, back_off,
                                                 normalize_angle)


def test_normalize_angle_endpoints():
    assert normalize_angle(math.pi) == pytest.approx(math.pi)
    assert normalize_angle(-math.pi) == pytest.approx(math.pi)
    assert normalize_angle(0.0) == pytest.approx(0.0)


def test_normalize_angle_wraps():
    assert normalize_angle(3.0 * math.pi / 2.0) == pytest.approx(-math.pi / 2.0)
    assert normalize_angle(-3.0 * math.pi / 2.0) == pytest.approx(math.pi / 2.0)
    assert normalize_angle(2.0 * math.pi + 0.3) == pytest.approx(0.3)
    assert normalize_angle(-2.0 * math.pi - 0.3) == pytest.approx(-0.3)


def test_angle_diff_wraps_across_pi():
    # 0.1 与 -0.1 的差是 0.2
    assert angle_diff(0.1, -0.1) == pytest.approx(0.2)
    # 跨 ±pi：pi-0.1 到 -pi+0.1 的有符号差是 -0.2
    assert angle_diff(math.pi - 0.1, -math.pi + 0.1) == pytest.approx(-0.2)
    assert abs_angle_diff(math.pi - 0.1, -math.pi + 0.1) == pytest.approx(0.2)


def test_pose_transform_and_compose():
    pose = Pose2D(1.0, 2.0, math.pi / 2.0)
    # 局部 +X 在父系中指向 +Y
    x, y = pose.transform_point(0.5, 0.0)
    assert x == pytest.approx(1.0)
    assert y == pytest.approx(2.5)

    composed = pose.compose(Pose2D(1.0, 0.0, 0.0))
    assert composed.x == pytest.approx(1.0)
    assert composed.y == pytest.approx(3.0)
    assert composed.yaw == pytest.approx(math.pi / 2.0)


def test_pose_inverse_roundtrip():
    pose = Pose2D(1.0, 2.0, 0.7)
    back = pose.compose(pose.inverse())
    assert back.x == pytest.approx(0.0, abs=1e-12)
    assert back.y == pytest.approx(0.0, abs=1e-12)
    assert back.yaw == pytest.approx(0.0, abs=1e-12)


def test_back_off_staging_geometry():
    nominal = Pose2D(1.0, 2.0, math.pi / 2.0)
    staging = back_off(nominal, 0.6)
    assert staging.x == pytest.approx(1.0)
    assert staging.y == pytest.approx(1.4)
    assert staging.yaw == pytest.approx(math.pi / 2.0)

    nominal = Pose2D(0.0, 0.0, math.pi)
    staging = back_off(nominal, 0.6)
    assert staging.x == pytest.approx(0.6)
    assert staging.y == pytest.approx(0.0, abs=1e-12)
