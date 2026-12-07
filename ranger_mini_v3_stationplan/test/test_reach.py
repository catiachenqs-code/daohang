"""环形可达模型边界测试（数值均为手算的合成几何，非实测臂参数）。"""
import math

import pytest

from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

# 与 config 默认值同量级的测试模型；臂基座在 base_link 前方 0.25 m。
MODEL = AnnulusReachModel(r_min=0.40, r_max=1.00, z_min=-0.10, z_max=1.20,
                          arm_offset_x=0.25, arm_offset_y=0.0,
                          arm_offset_z=0.0)


def test_arm_base_offset():
    ax, ay, az = MODEL.arm_base(Pose2D(0.0, 0.0, 0.0))
    assert (ax, ay, az) == pytest.approx((0.25, 0.0, 0.0))
    # 车头朝 +Y 时臂基座在 (0, 0.25)
    ax, ay, _ = MODEL.arm_base(Pose2D(0.0, 0.0, math.pi / 2.0))
    assert ax == pytest.approx(0.0, abs=1e-12)
    assert ay == pytest.approx(0.25)


def test_reachable_margin_value():
    # 目标 (1.0, 0, 0.5)：臂基座 (0.25,0,0)，r=0.75，dz=0.5。
    # 四个余量：0.75-0.4=0.35，1.0-0.75=0.25，0.5+0.1=0.6，1.2-0.5=0.7
    res = MODEL.check(Pose2D(0, 0, 0), (1.0, 0.0, 0.5))
    assert res.reachable is True
    assert res.margin == pytest.approx(0.25)


def test_too_close_rejected():
    # r=0.25 < r_min=0.40，余量 0.25-0.40=-0.15
    res = MODEL.check(Pose2D(0, 0, 0), (0.5, 0.0, 0.5))
    assert res.reachable is False
    assert res.margin == pytest.approx(-0.15)


def test_radius_boundaries_are_inclusive():
    # r=1.00 正好在 r_max 上
    res = MODEL.check(Pose2D(0, 0, 0), (1.25, 0.0, 0.5))
    assert res.reachable is True
    assert res.margin == pytest.approx(0.0, abs=1e-9)
    # r=1.01 越界 0.01
    res = MODEL.check(Pose2D(0, 0, 0), (1.26, 0.0, 0.5))
    assert res.reachable is False
    assert res.margin == pytest.approx(-0.01)


def test_height_boundaries_are_inclusive():
    res = MODEL.check(Pose2D(0, 0, 0), (1.0, 0.0, 1.20))
    assert res.reachable is True
    assert res.margin == pytest.approx(0.0, abs=1e-9)
    res = MODEL.check(Pose2D(0, 0, 0), (1.0, 0.0, 1.21))
    assert res.reachable is False
    assert res.margin == pytest.approx(-0.01)


def test_rotation_changes_reachability():
    # 车转 90° 后臂基座在 (0,0.25)；(0,1.25,0.5) 恰好 r=1.0 可达
    res = MODEL.check(Pose2D(0, 0, math.pi / 2.0), (0.0, 1.25, 0.5))
    assert res.reachable is True
    assert res.margin == pytest.approx(0.0, abs=1e-9)
    # 同一个点对未转向的车来说 r=sqrt(1.25^2+0.25^2)=1.2748 > 1.0
    res = MODEL.check(Pose2D(0, 0, 0), (0.0, 1.25, 0.5))
    assert res.reachable is False
    assert res.margin == pytest.approx(1.0 - math.hypot(1.25, 0.25))


def test_invalid_limits_rejected():
    with pytest.raises(ValueError):
        AnnulusReachModel(r_min=0.8, r_max=0.5)
    with pytest.raises(ValueError):
        AnnulusReachModel(r_min=-0.1)
    with pytest.raises(ValueError):
        AnnulusReachModel(z_min=1.0, z_max=0.5)
