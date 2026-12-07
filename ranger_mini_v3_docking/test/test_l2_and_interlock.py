"""T3 单测：L2 目标感知相对源中途丢失用锁定推算继续 + 机械臂收起联锁。"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "ranger_mini_v3_targetperception"))

from ranger_mini_v3_docking.controller import DockingController  # noqa: E402
from ranger_mini_v3_docking.pose_fusion import PoseFuser  # noqa: E402
from ranger_mini_v3_docking.pose_source import (  # noqa: E402
    SOURCE_ODOM_LOCKED, SOURCE_RELATIVE, SOURCE_TF, MultiSourceFuser)
from ranger_mini_v3_docking.sequencer import (  # noqa: E402
    PHASE_APPROACH, PHASE_DONE, DockingSequencer)
from ranger_mini_v3_targetperception.fitting import (  # noqa: E402
    TYPE_FLAT, FitParams, TargetPriorSpec, fit_target)
from ranger_mini_v3_targetperception.synthetic import make_flat_mesh_points  # noqa: E402
from ranger_mini_v3_targetperception.tracker import OdomTargetTracker  # noqa: E402


def _build_fuser(enable_odom_lock=True, max_travel=1.50):
    tf_fuser = PoseFuser(window_s=0.5, min_frames=3, stale_s=0.5, min_gate_m=0.30)
    rel_fuser = PoseFuser(window_s=0.5, min_frames=3, stale_s=0.25, min_gate_m=0.30)
    return MultiSourceFuser(
        {SOURCE_TF: tf_fuser, SOURCE_RELATIVE: rel_fuser},
        priors={SOURCE_TF: (0.04, 0.01), SOURCE_RELATIVE: (0.0004, 0.0004)},
        priority_gain=10.0,
        enable_odom_lock=enable_odom_lock,
        odom_lock_max_travel_m=max_travel,
        odom_drift_xy_per_m=0.02,
        odom_drift_yaw_per_m=0.02,
    )


def test_relative_loss_continues_via_odom_locked_against_biased_tf():
    """相对源中途丢失后，用锁定推算继续压过偏置 0.12 m 的 TF 源。"""
    fuser = _build_fuser(enable_odom_lock=True, max_travel=1.0)
    for i in range(6):
        t = i * 0.05
        fuser.add_odom(t, [1.0 + 0.05 * i, 2.0, 0.0])
        # target 系下真实车位 (-0.5 + 0.05*i, 0, 0)；AMCL TF 恒偏 +0.12 m
        fuser.add(SOURCE_TF, t, [-0.5 + 0.05 * i + 0.12, 2.0 - 2.0, 0.0])
        fuser.add(SOURCE_RELATIVE, t, [-0.5 + 0.05 * i, 0.0, 0.0],
                  var_xy=0.0004, var_yaw=0.0004)

    est_early = fuser.fuse(0.25)
    assert est_early.valid and est_early.source == "fused"

    # t=0.60 起 relative 断流；车继续沿 odom 前进 0.40 m（总里程 < 1.0 m）
    prev_disp = 0.0
    for step in range(1, 9):
        t = 0.25 + step * 0.10
        dx = 0.05 * step
        fuser.add_odom(t, [1.25 + dx, 2.0, 0.0])
        fuser.add(SOURCE_TF, t, [-0.25 + dx + 0.12, 0.0, 0.0])
        est = fuser.fuse(t)
        assert est.valid
        if SOURCE_ODOM_LOCKED in est.components:
            assert est.components[SOURCE_ODOM_LOCKED].pos_dispersion > prev_disp
            prev_disp = est.components[SOURCE_ODOM_LOCKED].pos_dispersion

    # 虽然 TF 有 +0.12 m 偏差且 relative 已断流，odom_locked 仍占主导，误差 < 0.01 m
    assert SOURCE_ODOM_LOCKED in est.components
    assert abs(est.pose[0] - (-0.25 + 0.40)) < 0.01

    # 超过 odom_lock_max_travel_m (1.0 m) 后，退回 TF 兜底
    for k in range(3):
        tf_t = 1.90 + k * 0.05
        fuser.add_odom(tf_t, [2.80, 2.0, 0.0])
        fuser.add(SOURCE_TF, tf_t, [1.30 + 0.12, 0.0, 0.0])
    est_far = fuser.fuse(2.0)
    assert est_far.valid and est_far.source == SOURCE_TF


def test_closed_loop_l2_blind_zone_docking_converges():
    """闭环：远处由点云拟合锁定 target，近处进入盲区停传拟合，靠 odom 锁定完成停靠。"""
    true_target_odom = (4.0, 2.0, 0.10)
    station_in_target = (-0.90, 0.0, 0.0)
    pts = make_flat_mesh_points(true_target_odom, noise_sigma=0.005, seed=9)
    prior = TargetPriorSpec(
        target_type=TYPE_FLAT,
        rough_x=4.15, rough_y=1.85, rough_yaw=0.0,
        size_x=0.58, size_y=0.58, size_z=0.52, z_min=0.45, z_max=0.60,
    )

    tracker = OdomTargetTracker()
    fuser = _build_fuser(enable_odom_lock=True, max_travel=1.50)
    seq = DockingSequencer(
        target_pose=station_in_target, tol_xy=0.08, tol_yaw=math.radians(5.0),
        controller=DockingController(lateral_enabled=False),
        settling_min_frames=3, settling_time_s=0.20, hold_time_s=0.50,
    )

    # 车从 station 后方 0.6 m 起步（target 系 x=-1.50）
    c, s = math.cos(true_target_odom[2]), math.sin(true_target_odom[2])
    bx = true_target_odom[0] + c * (-1.50) - s * 0.0
    by = true_target_odom[1] + s * (-1.50) + c * 0.0
    robot_odom = [bx, by, true_target_odom[2]]

    dt = 0.05
    for step in range(400):
        t = step * dt
        tracker.update_odom(t, robot_odom)
        fuser.add_odom(t, robot_odom)

        # 计算当前到目标中心距离：小于 1.15 m 时模拟进入传感器盲区，不再给新点云拟合
        dist_to_target = math.hypot(
            robot_odom[0] - true_target_odom[0],
            robot_odom[1] - true_target_odom[1],
        )
        if dist_to_target > 1.15:
            fit = fit_target(pts, prior, FitParams())
            tracker.update_perception(t, fit, odom_pose=robot_odom)

        rel = tracker.predict_relative_pose(t, station_in_target=None)
        if rel is not None and not rel.blind_reckoning:
            fuser.add(SOURCE_RELATIVE, t, rel.pose_in_frame,
                      var_xy=rel.var_xy, var_yaw=rel.var_yaw)

        # 偏置 0.12 m 的 AMCL TF 作为对比干扰源
        if rel is not None:
            fuser.add(SOURCE_TF, t, (rel.pose_in_frame[0] + 0.12,
                                     rel.pose_in_frame[1] - 0.05,
                                     rel.pose_in_frame[2]))

        est = fuser.fuse(t)
        out = seq.step(t, est, arm_stowed=True)
        if out.done:
            break
        vx, _, wz = out.cmd
        robot_odom[0] += vx * math.cos(robot_odom[2]) * dt
        robot_odom[1] += vx * math.sin(robot_odom[2]) * dt
        robot_odom[2] += wz * dt

    assert seq.done and seq.success, f"停靠失败: {seq.detail}"
    assert seq.phase == PHASE_DONE
    # 核对真实位置误差（target 系下应接近 station_in_target = (-0.90, 0.0, 0.0)）
    dx = robot_odom[0] - true_target_odom[0]
    dy = robot_odom[1] - true_target_odom[1]
    u = c * dx + s * dy
    v = -s * dx + c * dy
    true_err = math.hypot(u - station_in_target[0], v - station_in_target[1])
    # 非全向底盘的位置锁存半径 = tol_xy * fine_margin，锁存后只修朝向、不再平移，
    # 因此终态位置误差的设计上界就是锁存半径；验收线仍是 tol_xy。
    assert true_err <= seq.tol_xy, f"盲区闭环停靠超出容差: {true_err:.4f} m"
    assert true_err < seq.tol_xy * seq.fine_margin + 0.005, (
        f"盲区闭环停靠真实误差超出锁存半径: {true_err:.4f} m")


def test_arm_unstowed_forces_zero_cmd_and_pauses_timers():
    """机械臂未收起时，所有阶段强制输出零速且不误触发超时。"""
    from ranger_mini_v3_docking.pose_fusion import FusedEstimate

    seq = DockingSequencer(
        target_pose=[0.0, 0.0, 0.0], tol_xy=0.08, tol_yaw=0.08,
        controller=DockingController(), settling_min_frames=2,
        settling_time_s=0.10, total_timeout_s=2.0,
    )
    est = FusedEstimate(
        pose=np.array([-0.6, 0.0, 0.0]), valid=True,
        n_frames=5, n_raw=5, pos_dispersion=0.0, yaw_dispersion=0.0, age=0.0,
    )
    # 先停稳进入 APPROACH 并产生非零速度
    for i in range(6):
        out = seq.step(i * 0.05, est, arm_stowed=True)
    assert seq.phase == PHASE_APPROACH
    assert out.cmd[0] > 0.0

    # 机械臂展开（超过 total_timeout_s=2.0 的 3 秒期间），必须始终零速且不超时
    for i in range(60):
        t = 0.30 + i * 0.05
        out = seq.step(t, est, arm_stowed=False)
        assert out.cmd == (0.0, 0.0, 0.0)
        assert not out.done
        assert "未收起" in out.detail

    # 机械臂收起后恢复运动
    out = seq.step(3.35, est, arm_stowed=True)
    assert not out.done
    assert out.cmd[0] > 0.0
