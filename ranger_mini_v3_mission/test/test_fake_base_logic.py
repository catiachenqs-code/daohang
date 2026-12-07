"""假底盘纯逻辑单测（无 ROS）。"""
import math
import random

import pytest

from ranger_mini_v3_mission import fake_base_logic as fb


def test_unicycle_straight_line():
    pose = (0.0, 0.0, 0.0)
    for _ in range(100):
        pose = fb.step_unicycle(pose, 0.5, 0.0, 0.01)      # 0.5 m/s × 1 s
    assert pose[0] == pytest.approx(0.5, abs=1e-9)
    assert pose[1] == pytest.approx(0.0, abs=1e-9)


def test_unicycle_quarter_turn_circle():
    # v=1, w=1 绕半径 1 的圆，走 π/2 弧长 → 终点 (1, 1)，yaw=π/2
    pose = (0.0, 0.0, 0.0)
    n = 5000
    dt = (math.pi / 2) / n
    for _ in range(n):
        pose = fb.step_unicycle(pose, 1.0, 1.0, dt)
    assert pose[0] == pytest.approx(1.0, abs=1e-4)
    assert pose[1] == pytest.approx(1.0, abs=1e-4)
    assert pose[2] == pytest.approx(math.pi / 2, abs=1e-6)


def test_wrap_angle_boundary():
    assert fb.wrap_angle(math.pi) == pytest.approx(math.pi)
    assert fb.wrap_angle(-math.pi) == pytest.approx(math.pi)
    assert fb.wrap_angle(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


def test_clamp():
    assert fb.clamp(5.0, 1.0) == 1.0
    assert fb.clamp(-5.0, 1.0) == -1.0
    assert fb.clamp(0.3, 1.0) == 0.3


def test_estimator_zero_sigma_is_identity():
    est = fb.NoisyEstimator(0.0, 0.0, seed=1)
    assert est.estimate((1.0, 2.0, 0.3)) == (1.0, 2.0, 0.3)


def test_estimator_deterministic_and_scale():
    a = fb.NoisyEstimator(0.08, 0.02, seed=7)
    b = fb.NoisyEstimator(0.08, 0.02, seed=7)
    xs = []
    for _ in range(2000):
        pa, pb = a.estimate((0.0, 0.0, 0.0)), b.estimate((0.0, 0.0, 0.0))
        assert pa == pb
        xs.append(pa[0])
    mean = sum(xs) / len(xs)
    sd = math.sqrt(sum((v - mean) ** 2 for v in xs) / len(xs))
    assert sd == pytest.approx(0.08, rel=0.1)
    assert abs(mean) < 0.01


def test_glide_endpoints_and_shortest_yaw():
    s, e = (0.0, 0.0, math.radians(170)), (2.0, 0.0, math.radians(-170))
    assert fb.glide_pose(s, e, 0.0) == pytest.approx(s)
    mid = fb.glide_pose(s, e, 0.5)
    assert mid[0] == pytest.approx(1.0)
    assert abs(math.degrees(mid[2])) == pytest.approx(180.0, abs=1e-6)   # 走 20° 短弧，不绕远
    assert fb.glide_pose(s, e, 2.0)[0] == pytest.approx(2.0)             # frac 被截断到 1


def test_goal_with_error_zero_sigma_returns_goal():
    rng = random.Random(0)
    assert fb.goal_with_error((1.0, 2.0, 0.5), 0.0, 0.0, rng) == (1.0, 2.0, 0.5)
