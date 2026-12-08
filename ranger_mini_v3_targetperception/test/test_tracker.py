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


def _fit_partial(x, y, yaw, span_y=0.40):
    return FitResult(
        ok=True, x=x, y=y, yaw=yaw, confidence=0.9,
        span_x=0.58, span_y=span_y, n_inliers=120,
        var_xy=0.000225, var_yaw=0.000225, partial=True,
        reason="ok_partial",
    )


def test_lock_gate_n2_rejects_inconsistent_frames():
    """gate_N2：两帧位置互差超过 0.05 m 时不得锁定。"""
    tracker = OdomTargetTracker(TrackerParams(lock_confirm_frames=2))
    # 第 1 帧
    assert tracker.update_perception(0.0, _good_fit(4.00, 1.85, 0.0), (2.5, 2.0, 0.0))
    # 第 2 帧跳了 0.12 m（不一致）→ 不能锁
    assert tracker.update_perception(0.1, _good_fit(4.12, 1.85, 0.0), (2.5, 2.0, 0.0))
    assert not tracker.locked
    # 第 3 帧与第 2 帧一致 → 锁定，被锁帧应为第 3 帧
    assert tracker.update_perception(0.2, _good_fit(4.13, 1.85, 0.0), (2.5, 2.0, 0.0))
    assert tracker.locked
    assert tracker.lock_frame_info == (False, 0.58, 0.58)


def test_lock_gate_requires_full_frame_when_configured():
    """双保险：require_full_frame_for_lock=True 时 partial 帧一致也不得锁定；
    关掉后同样的帧序列可以锁定（M2-2 宽目标近距适配余量）。"""
    # 开启：两帧都是 partial 且一致 → 不锁
    t1 = OdomTargetTracker(TrackerParams(lock_confirm_frames=2,
                                         require_full_frame_for_lock=True))
    t1.update_perception(0.0, _fit_partial(4.00, 1.85, 0.0), (2.5, 2.0, 0.0))
    t1.update_perception(0.1, _fit_partial(4.01, 1.85, 0.0), (2.5, 2.0, 0.0))
    assert not t1.locked
    # 一致帧里混入一帧 partial → 仍不锁
    t1.update_perception(0.2, _good_fit(4.01, 1.85, 0.0), (2.5, 2.0, 0.0))
    assert not t1.locked
    # 两帧都完整且一致 → 锁
    t1.update_perception(0.3, _good_fit(4.02, 1.85, 0.0), (2.5, 2.0, 0.0))
    assert t1.locked

    # 关闭：partial 一致帧可直接锁
    t2 = OdomTargetTracker(TrackerParams(lock_confirm_frames=2,
                                         require_full_frame_for_lock=False))
    t2.update_perception(0.0, _fit_partial(4.00, 1.85, 0.0), (2.5, 2.0, 0.0))
    t2.update_perception(0.1, _fit_partial(4.01, 1.85, 0.0), (2.5, 2.0, 0.0))
    assert t2.locked
    assert t2.lock_frame_info[0] is True


def test_lock_gate_yaw_consistency():
    """gate_N2 航向门限：两帧 yaw 互差超过 0.10 rad 不得锁定。"""
    tracker = OdomTargetTracker(TrackerParams(lock_confirm_frames=2))
    tracker.update_perception(0.0, _good_fit(4.00, 1.85, 0.0), (2.5, 2.0, 0.0))
    tracker.update_perception(0.1, _good_fit(4.00, 1.85, 0.20), (2.5, 2.0, 0.0))
    assert not tracker.locked
    tracker.update_perception(0.2, _good_fit(4.00, 1.85, 0.25), (2.5, 2.0, 0.0))
    assert tracker.locked


def _locked_tracker():
    tracker = OdomTargetTracker(TrackerParams(lock_confirm_frames=2))
    tracker.update_perception(0.0, _good_fit(4.00, 2.00, 0.0), (2.5, 2.0, 0.0))
    tracker.update_perception(0.1, _good_fit(4.00, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.locked
    return tracker


def test_locked_tracker_holds_against_transient_drift():
    """fix3 case_2 实锤：锁定后连续 9 帧偏 0.24 m（在 update_gate 内）不得拖走锁定点。"""
    tracker = _locked_tracker()
    for i in range(9):
        ok = tracker.update_perception(0.2 + 0.1 * i, _good_fit(4.24, 2.00, 0.0), (2.5, 2.0, 0.0))
        assert ok is False
        assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=1e-9)
    est = tracker.predict_relative_pose(1.1, station_in_target=(-0.9, 0.0, 0.0))
    assert est.pose_in_frame[:2] == pytest.approx((-0.6, 0.0), abs=1e-6)
    # 漂移帧过去后，门内好帧恢复正常平滑，锁定点仍不动
    assert tracker.update_perception(1.2, _good_fit(4.00, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=1e-9)


def test_locked_tracker_relocks_on_persistent_drift():
    """漂移持续到 drift_confirm_frames 帧且彼此一致 → 视为真实漂移，重锁到中位数。"""
    tracker = _locked_tracker()
    n = tracker.params.drift_confirm_frames
    for i in range(n - 1):
        assert not tracker.update_perception(0.2 + 0.1 * i, _good_fit(4.24, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=1e-9)
    assert tracker.update_perception(0.2 + 0.1 * (n - 1), _good_fit(4.24, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.24, abs=1e-9)
    # 漂移帧彼此不一致（在两个相距 0.2 m 的点间跳动）→ 不得重锁
    tracker = _locked_tracker()
    for i in range(n + 5):
        x = 4.20 if i % 2 == 0 else 4.14
        assert not tracker.update_perception(0.2 + 0.1 * i, _good_fit(x, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=1e-9)


def test_locked_tracker_small_corrections_still_smooth():
    """紧门限内（< lock_hold_gate_m）的小修正仍按 alpha 正常平滑。"""
    tracker = _locked_tracker()
    assert tracker.update_perception(0.2, _good_fit(4.06, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.0 + 0.35 * 0.06, abs=1e-9)


def test_lock_resets_prelock_partial_pollution():
    """回归（m2_1_fix5/fix6 的 0.12 m 底噪）：锁定前 3 帧偏 0.35 m 的 partial 残片
    会进 EMA；锁定瞬间必须用窗口内干净帧覆写锁点，且锁定后好帧不得被紧门限挡住。"""
    tracker = OdomTargetTracker(TrackerParams(lock_confirm_frames=2))
    for i in range(3):
        assert tracker.update_perception(0.1 * i, _fit_partial(4.35, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert not tracker.locked
    polluted = tracker.target_in_odom[0]
    assert polluted > 4.10                      # 旧实现：EMA 已被残片污染
    assert tracker.update_perception(0.4, _good_fit(4.00, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert not tracker.locked                   # 第 1 个干净帧：窗口 [残片, 干净] 不一致
    assert tracker.update_perception(0.5, _good_fit(4.00, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.locked
    assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=0.01)
    # 锁定后真正的好帧仍被接受（不再被紧门限当成漂移挡掉）
    assert tracker.update_perception(0.6, _good_fit(4.00, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=0.01)


def test_drift_relock_uses_full_confirm_window():
    """off-by-one 回归：重锁必须由满 drift_confirm_frames 帧一致触发，中位数取全部帧。"""
    tracker = _locked_tracker()
    n = tracker.params.drift_confirm_frames
    for i in range(n - 1):
        assert not tracker.update_perception(0.2 + 0.1 * i, _good_fit(4.24, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.00, abs=1e-9)
    # 第 n 帧到来时缓冲恰好满 n 帧 → 重锁
    assert tracker.update_perception(0.2 + 0.1 * (n - 1), _good_fit(4.24, 2.00, 0.0), (2.5, 2.0, 0.0))
    assert tracker.target_in_odom[0] == pytest.approx(4.24, abs=1e-9)
