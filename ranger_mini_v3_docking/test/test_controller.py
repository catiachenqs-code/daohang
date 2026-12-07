"""对接控制器单测：限幅、加速度斜坡、死区、模式切换、不倒车。"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking.controller import DockingController  # noqa: E402
from ranger_mini_v3_docking.se2 import wrap_angle  # noqa: E402

DT = 0.05


def _run(ctrl, pose, target, steps, fine=False):
    out = []
    p = np.array(pose, float)
    for _ in range(steps):
        out.append(ctrl.step(p, target, DT, fine=fine))
    return out


def test_ramp_limits_first_command():
    c = DockingController()
    vx, vy, wz = c.step([0, 0, 0], [0.20, 0, 0], DT)
    # 斜坡 0.3 m/s^2 * 0.05 s = 0.015
    assert abs(vx - 0.015) < 1e-9
    assert vy == 0.0
    assert wz == 0.0


def test_approach_speed_cap():
    c = DockingController(max_linear_approach=0.20)
    cmds = _run(c, [0, 0, 0], [1.0, 0, 0], 100)
    assert max(v[0] for v in cmds) <= 0.20 + 1e-9
    assert abs(cmds[-1][0] - 0.20) < 1e-9


def test_fine_speed_cap():
    c = DockingController(max_linear_fine=0.05)
    cmds = _run(c, [0, 0, 0], [1.0, 0, 0], 100, fine=True)
    assert max(v[0] for v in cmds) <= 0.05 + 1e-9
    assert abs(cmds[-1][0] - 0.05) < 1e-9


def test_angular_cap_and_accel():
    c = DockingController(max_angular=0.30, max_angular_accel=0.60)
    # 目标在侧前方，先原地转，首帧角速度受斜坡限制
    cmds = _run(c, [0, 0, 0], [0.2, 0.2, math.pi], 100)
    assert max(abs(v[2]) for v in cmds) <= 0.30 + 1e-9
    assert abs(cmds[0][2]) == pytest.approx(0.60 * DT, abs=1e-12)


def test_deadband_holds_zero():
    c = DockingController()
    vx, vy, wz = c.step([0.002, 0.001, 0.006], [0.0, 0.0, 0.0], DT)
    assert (vx, vy, wz) == (0.0, 0.0, 0.0)
    assert c.mode == "hold"


def test_differential_reverses_for_target_behind():
    c = DockingController(lateral_enabled=False)
    # 目标在正后方 0.5 m：允许低速倒车，vy 恒为 0
    cmds = _run(c, [0, 0, 0], [-0.5, 0.0, 0.0], 10)
    assert all(v[1] == 0.0 for v in cmds)
    assert cmds[0][0] < 0.0
    assert abs(cmds[0][2]) < 1e-9
    assert c.mode == "diff_reverse"


def test_differential_no_reverse_near_target():
    c = DockingController(lateral_enabled=False)
    # 距离 4 cm < reverse_min_distance：不倒车，原地转向
    vx, vy, wz = c.step([0, 0, 0], [-0.04, 0.0, 0.0], DT)
    assert vx == 0.0
    assert vy == 0.0
    assert abs(wz) > 0.0


def test_differential_reverse_exits_at_stop_distance():
    c = DockingController(lateral_enabled=False)
    c.step([0, 0, 0], [-0.5, 0.0, 0.0], DT)
    assert c.mode == "diff_reverse"
    vx, _, _ = c.step([0, 0, 0], [-0.02, 0.0, 0.0], DT)
    assert vx == 0.0
    assert c.mode != "diff_reverse"
    # 连续 4 帧确认后进入“只对朝向”
    for _ in range(3):
        vx, _, _ = c.step([0, 0, 0], [-0.02, 0.0, 0.0], DT)
    assert c.mode == "diff_align"
    assert vx == 0.0


def test_differential_turn_then_drive():
    c = DockingController(lateral_enabled=False)
    # 初始朝 +x，目标在 +x：直接前进
    vx, vy, wz = c.step([0, 0, 0], [0.5, 0, 0], DT)
    assert vx > 0.0
    assert vy == 0.0
    assert abs(wz) < 1e-9


def test_differential_final_rotation_only():
    c = DockingController(lateral_enabled=False)
    for _ in range(8):
        vx, vy, wz = c.step([0, 0, 0], [0.02, 0.0, 0.5], DT)
    assert c.mode == "diff_align"
    assert vx == 0.0
    assert vy == 0.0
    assert wz > 0.0


def test_differential_stop_radius_latches_alignment():
    c = DockingController(lateral_enabled=False, stop_hysteresis=0.03,
                          stop_confirm_frames=3)
    # 位置误差 4 cm、目标朝向差 0.3 rad；连续 3 帧后才锁存为只对朝向
    for _ in range(2):
        c.step([0, 0, 0], [0.04, 0.0, 0.3], DT,
               fine=True, stop_radius=0.05)
    assert not c._position_done
    vx, vy, wz = c.step([0, 0, 0], [0.04, 0.0, 0.3], DT,
                        fine=True, stop_radius=0.05)
    assert c._position_done
    assert c.mode == "diff_align"
    # 平移速度按斜坡衰减到 0
    for _ in range(3):
        vx, vy, wz = c.step([0, 0, 0], [0.04, 0.0, 0.3], DT,
                            fine=True, stop_radius=0.05)
    assert vx == 0.0
    assert vy == 0.0
    assert wz > 0.0
    # 噪声把估计推到 6 cm（< 5+3 cm 滞回）仍保持对准
    vx, _, wz = c.step([0, 0, 0.1], [0.06, 0.0, 0.3], DT,
                       fine=True, stop_radius=0.05)
    assert vx == 0.0
    # 连续 3 帧超过 8 cm 才重新平移
    for _ in range(3):
        vx, _, _ = c.step([0, 0, 0.1], [0.09, 0.0, 0.3], DT,
                          fine=True, stop_radius=0.05)
    assert vx != 0.0


def test_diff_turn_rotates_toward_target_point_not_away():
    """diff_turn 的转向必须与目标点方位角同号（朝目标点转），两侧对称。

    fix3 case_2 日志里 diff_turn 期间"站位朝向误差"从 0.75 涨到 1.75 rad，
    这是因为该子状态按定义转向目标点而非站位朝向；本用例固化"符号不反"。
    """
    c = DockingController(lateral_enabled=False, k_heading=1.0,
                          bearing_filter_alpha=0.0, reverse_enter_angle=3.14,
                          max_angular=5.0, max_angular_accel=100.0)
    left = (0.25 * math.cos(0.8), 0.25 * math.sin(0.8), 0.0)
    vx, vy, wz = c.step([0, 0, 0], left, DT)
    assert c.mode == "diff_turn"
    assert vx == 0.0 and vy == 0.0
    assert wz > 0.0 and abs(wz - 0.8) < 1e-9
    right = (left[0], -left[1], 0.0)
    vx, vy, wz = c.step([0, 0, 0], right, DT)
    assert c.mode == "diff_turn"
    assert wz < 0.0 and abs(wz + 0.8) < 1e-9
    # 回绕：目标在 -x 侧略偏右（方位角 ≈ -π+0.3），必须顺时针短路径转
    behind = (-0.25 * math.cos(0.3), -0.25 * math.sin(0.3), 0.0)
    _, _, wz = c.step([0, 0, 0], behind, DT)
    assert wz < 0.0 and abs(wz + (math.pi - 0.3)) < 1e-9


def test_position_latch_release_resets_bearing_filter():
    """锁存释放后首帧必须用当前方位角，而不是锁存期间冻结的旧值。"""
    c = DockingController(lateral_enabled=False, stop_hysteresis=0.03,
                          stop_confirm_frames=3, k_heading=1.0,
                          bearing_filter_alpha=0.2, reverse_enter_angle=3.14,
                          max_angular=5.0, max_angular_accel=100.0)
    for _ in range(6):
        c.step([0, 0, 0], [0.04, 0.0, 0.3], DT, fine=True, stop_radius=0.05)
    assert c._position_done
    assert c._bearing_filt is not None and abs(c._bearing_filt) < 1e-9
    # 估计跳变：目标跳到左后方（方位角 ≈ 1.77 rad），连续 3 帧释放锁存
    jumped = (-0.05, 0.25, 0.3)
    for _ in range(3):
        c.step([0, 0, 0], jumped, DT, fine=True, stop_radius=0.05)
    assert not c._position_done
    _, _, wz = c.step([0, 0, 0], jumped, DT, fine=True, stop_radius=0.05)
    assert wz > 1.0            # 若沿用冻结的 0 方位角，这里只有 0.2×1.77≈0.35
    c = DockingController(lateral_enabled=True)
    vx, vy, wz = c.step([0, 0, 0], [0.0, 0.10, 0.0], DT)
    assert vx == pytest.approx(0.0, abs=1e-9)
    assert vy > 0.0
    # 限幅 + 斜坡后仍沿 +y
    assert abs(vy - 0.015) < 1e-9


def test_omni_body_frame_rotation():
    # 机器人朝 +y（yaw=pi/2），目标在其正前方（世界 +y）
    c = DockingController(lateral_enabled=True)
    vx, vy, _ = c.step([0, 0, math.pi / 2], [0, 0.2, math.pi / 2], DT)
    assert vx > 0.0
    assert abs(vy) < 1e-9


def test_omni_caps_vector_norm():
    c = DockingController(lateral_enabled=True,
                          max_linear_approach=0.20)
    cmds = _run(c, [0, 0, 0], [1.0, 1.0, 0.0], 200)
    for vx, vy, _ in cmds:
        assert math.hypot(vx, vy) <= 0.20 + 1e-9


def test_accel_limit_between_steps():
    c = DockingController()
    prev = (0.0, 0.0, 0.0)
    for _ in range(50):
        cur = c.step([0, 0, 0], [1.0, 0.0, 0.0], DT)
        assert abs(cur[0] - prev[0]) <= 0.30 * DT + 1e-9
        prev = cur


def test_reset_zeros_ramp():
    c = DockingController()
    _run(c, [0, 0, 0], [1.0, 0, 0], 20)
    c.reset()
    vx, _, _ = c.step([0, 0, 0], [1.0, 0, 0], DT)
    assert abs(vx - 0.015) < 1e-9


def test_bearing_filter_reduces_jitter():
    # 交替 ±0.4 rad 的方位噪声不应每帧翻转转向方向
    c = DockingController(bearing_filter_alpha=0.5)
    target = [0.4, 0.0, 0.0]
    signs = []
    for i in range(40):
        pose = [0.0, 0.04 if i % 2 == 0 else -0.04, 0.0]
        _, _, wz = c.step(pose, target, DT)
        if abs(wz) > 1e-6:
            signs.append(1 if wz > 0 else -1)
    flips = sum(1 for a, b in zip(signs, signs[1:]) if a != b)
    assert flips <= 4


def test_yaw_wrap_target():
    c = DockingController()
    # 当前 yaw=3.1，目标 -3.1：短角差约 +0.083
    for _ in range(12):
        _, _, wz = c.step([0, 0, 3.1], [0, 0, -3.1], DT)
    assert c.mode == "diff_align"
    assert wz > 0.0
    assert abs(wz) <= 0.30 + 1e-9


def test_inputs_not_mutated():
    c = DockingController()
    pose = np.array([0.0, 0.0, 3.1])
    target = np.array([0.1, 0.0, -3.1])
    c.step(pose, target, DT)
    assert pose[2] == 3.1 and target[2] == -3.1
    assert wrap_angle(pose[2]) == wrap_angle(3.1)
