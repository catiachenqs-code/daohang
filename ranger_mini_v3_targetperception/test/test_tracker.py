"""T1 里程计锁定与盲区推算单测。"""
from __future__ import annotations

import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_targetperception.fitting import FitResult  # noqa: E402
from ranger_mini_v3_targetperception.tracker import (  # noqa: E402
    OdomTargetTracker,
    TrackerParams,
)


def _good_fit(x=4.0, y=1.85, yaw=0.2):
    return FitResult(
        ok=True, x=x, y=y, yaw=yaw, confidence=0.9,
        span_x=0.58, span_y=0.58, n_inliers=120,
        var_xy=0.000225, var_yaw=0.000225,
    )


def test_lock_and_blind_reckoning_grows_covariance():
    tracker = OdomTargetTracker(TrackerParams(lock_confirm_frames=2))
    # 远处 t=0.0, 0.1 看清目标并锁定
    assert tracker.update_perception(0.0, _good_fit(4.0, 2.0, 0.0), (2.5, 2.0, 0.0))
    assert not tracker.locked
    assert tracker.update_perception(0.1, _good_fit(4.0, 2.0, 0.0), (2.6, 2.0, 0.0))
    assert tracker.locked

    est0 = tracker.predict_relative_pose(0.1, station_in_target=(-0.9, 0.0, 0.0))
    assert est0 is not None and est0.valid and not est0.blind_reckoning
    # 车在 target=(-0.9,0,0) 后方的 (-1.4,0,0) -> station 下 x=-0.5
    assert est0.pose_in_frame == pytest.approx((-0.5, 0.0, 0.0), abs=1e-6)

    # 进入盲区：之后不再调用 update_perception，只推里程计前行 0.5 m 并转向 0.2 rad
    prev_vxy = est0.var_xy
    prev_vyaw = est0.var_yaw
    for step in range(1, 11):
        t = 0.2 + step * 0.1
        tracker.update_odom(t, (2.6 + 0.05 * step, 2.0, 0.02 * step))
        est = tracker.predict_relative_pose(t, station_in_target=(-0.9, 0.0, 0.0), stale_perception_s=0.15)
        assert est is not None and est.valid
        assert est.var_xy > prev_vxy
        assert est.var_yaw > prev_vyaw
        prev_vxy, prev_vyaw = est.var_xy, est.var_yaw

    assert est.blind_reckoning is True
    # 最终车在 odom=(3.1, 2.0, 0.2)，相对 target=(4.0, 2.0, 0.0) 是 (-0.9, 0.0, 0.2)，
    # 相对 station=(-0.9, 0.0, 0.0) 是 (0.0, 0.0, 0.2)
    assert est.pose_in_frame == pytest.approx((0.0, 0.0, 0.2), abs=1e-6)


def test_locked_tracker_rejects_outlier_and_resets_on_reverify():
    tracker = OdomTargetTracker(TrackerParams(lock_confirm_frames=2, update_gate_m=0.25))
    tracker.update_perception(0.0, _good_fit(4.0, 2.0, 0.0), (2.5, 2.0, 0.0))
    tracker.update_perception(0.1, _good_fit(4.0, 2.0, 0.0), (2.5, 2.0, 0.0))
    assert tracker.locked

    # 离群跳变 0.8 m 必须被拒
    accepted = tracker.update_perception(0.2, _good_fit(4.8, 2.0, 0.0), (2.5, 2.0, 0.0))
    assert accepted is False
    assert tracker.target_in_odom == pytest.approx((4.0, 2.0, 0.0), abs=1e-6)

    # 走一段盲区后协方差上升，随后 VERIFY 阶段重新看到目标，漂移清零
    tracker.update_odom(0.8, (3.1, 2.0, 0.0))
    est_blind = tracker.predict_relative_pose(0.8)
    assert est_blind.var_xy > 0.0003
    assert tracker.update_perception(0.9, _good_fit(4.0, 2.0, 0.0), (3.1, 2.0, 0.0))
    est_refreshed = tracker.predict_relative_pose(0.9)
    assert est_refreshed.var_xy < est_blind.var_xy
    assert tracker.traveled_since_fit_m == pytest.approx(0.0)
