"""多帧稳健融合单测：离群剔除、圆均值、失效判据。"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking.pose_fusion import PoseFuser  # noqa: E402


def _feed(fuser, t0, poses, dt=0.05):
    for i, p in enumerate(poses):
        fuser.add(t0 + i * dt, p)


def test_outlier_rejected_and_median_used():
    f = PoseFuser(window_s=1.0, min_frames=4, stale_s=0.5, min_gate_m=0.02)
    _feed(f, 0.0, [[1.0, 1.0, 0.0]] * 4 + [[9.0, -5.0, 2.0]])
    est = f.fuse(0.20)
    assert est.valid
    assert est.n_raw == 5
    assert est.n_frames == 4
    assert abs(est.pose[0] - 1.0) < 1e-9
    assert abs(est.pose[1] - 1.0) < 1e-9
    assert abs(est.pose[2]) < 1e-9
    assert est.pos_dispersion < 1e-9


def test_too_few_after_rejection_is_invalid():
    f = PoseFuser(window_s=1.0, min_frames=3, stale_s=0.5, min_gate_m=0.02)
    _feed(f, 0.0, [[0.0, 0.0, 0.0], [0.001, 0.0, 0.0], [5.0, 5.0, 1.0]])
    est = f.fuse(0.10)
    assert not est.valid
    assert "剔除" in est.reason


def test_insufficient_frames_invalid():
    f = PoseFuser(window_s=1.0, min_frames=5, stale_s=0.5)
    _feed(f, 0.0, [[0.0, 0.0, 0.0]] * 4)
    est = f.fuse(0.15)
    assert not est.valid
    assert est.n_raw == 4
    assert "不足" in est.reason


def test_stale_observation_invalid():
    f = PoseFuser(window_s=1.0, min_frames=3, stale_s=0.2)
    _feed(f, 0.0, [[0.0, 0.0, 0.0]] * 5)
    assert f.fuse(0.18).valid
    est = f.fuse(0.45)
    assert not est.valid
    assert "过期" in est.reason


def test_window_prunes_old_frames():
    f = PoseFuser(window_s=0.30, min_frames=2, stale_s=1.0)
    f.add(0.0, [0.0, 0.0, 0.0])
    f.add(0.05, [0.0, 0.0, 0.0])
    f.add(1.0, [1.0, 0.0, 0.0])
    assert len(f) == 1
    est = f.fuse(1.0)
    assert not est.valid
    assert est.n_raw == 1


def test_yaw_circular_mean_across_pi():
    f = PoseFuser(window_s=1.0, min_frames=3, stale_s=0.5)
    yaws = [math.pi - 0.03, -math.pi + 0.02, math.pi - 0.01]
    _feed(f, 0.0, [[0.0, 0.0, y] for y in yaws])
    est = f.fuse(0.10)
    assert est.valid
    assert abs(abs(est.pose[2]) - math.pi) < 0.05
    assert est.yaw_dispersion < 0.05


def test_dispersion_reports_noise_level():
    rng = np.random.default_rng(7)
    f = PoseFuser(window_s=1.0, min_frames=10, stale_s=0.5,
                  min_gate_m=0.001)
    poses = [[rng.normal(0.0, 0.08), rng.normal(0.0, 0.08), 0.0]
             for _ in range(40)]
    _feed(f, 0.0, poses)
    est = f.fuse(1.99)
    assert est.valid
    assert 0.02 < est.pos_dispersion < 0.15
    assert abs(est.pose[0]) < 0.05
    assert abs(est.pose[1]) < 0.05


def test_nonfinite_raises():
    f = PoseFuser()
    with pytest.raises(ValueError):
        f.add(0.0, [float("nan"), 0.0, 0.0])


def test_reset_clears_history():
    f = PoseFuser(min_frames=2)
    _feed(f, 0.0, [[0.0, 0.0, 0.0]] * 3)
    f.reset()
    assert len(f) == 0
    assert not f.fuse(0.1).valid
