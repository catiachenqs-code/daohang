#!/usr/bin/env python3
"""anchor_eval 单测：yaw 回绕边界、已知数值、p95 统计。"""

import math

import pytest

from ranger_mini_v3_mission.anchor_eval import (compute_anchor_error, summarize_errors,
                                                transform_pose, wrap_angle)


def test_yaw_wrap_boundary_pi_and_minus_pi():
    pos, yaw = compute_anchor_error((0.0, 0.0, math.pi), (0.0, 0.0, -math.pi))
    assert pos == pytest.approx(0.0, abs=1e-12)
    assert yaw == pytest.approx(0.0, abs=1e-12)


def test_yaw_wrap_small_offset_across_seam():
    truth = math.pi - 0.1
    nominal = -math.pi + 0.1
    _, yaw = compute_anchor_error((0.0, 0.0, truth), (0.0, 0.0, nominal))
    assert yaw == pytest.approx(0.2, abs=1e-9)


def test_known_position_and_yaw_error():
    pos, yaw = compute_anchor_error((1.0, 2.0, 0.5), (4.0, 6.0, 0.2))
    assert pos == pytest.approx(5.0, abs=1e-12)
    assert yaw == pytest.approx(0.3, abs=1e-12)


def test_error_is_absolute_negative_yaw():
    _, yaw = compute_anchor_error((0.0, 0.0, -0.4), (0.0, 0.0, 0.1))
    assert yaw == pytest.approx(0.5, abs=1e-12)


def test_compute_accepts_dict_pose():
    pos, yaw = compute_anchor_error({'x': 0.0, 'y': 3.0, 'yaw': 1.0},
                                    {'x': 4.0, 'y': 0.0, 'yaw': 0.5})
    assert pos == pytest.approx(5.0)
    assert yaw == pytest.approx(0.5)


def test_transform_pose_fixed_frame():
    x, y, yaw = transform_pose((1.0, 0.0, 0.0), (10.0, 20.0, math.pi / 2))
    assert x == pytest.approx(10.0)
    assert y == pytest.approx(21.0)
    assert yaw == pytest.approx(math.pi / 2)


def test_transform_pose_yaw_wraps():
    _, _, yaw = transform_pose((0.0, 0.0, 3.0), (0.0, 0.0, 3.0))
    assert yaw == pytest.approx(wrap_angle(6.0))


def test_summarize_mean_and_p95_known_values():
    stats = summarize_errors([(0.1, 0.01), (0.2, 0.02), (0.3, 0.03)])
    assert stats['count'] == 3
    assert stats['mean_pos'] == pytest.approx(0.2)
    assert stats['mean_yaw'] == pytest.approx(0.02)
    assert stats['p95_pos'] == pytest.approx(0.29)
    assert stats['p95_yaw'] == pytest.approx(0.029)


def test_summarize_single_sample():
    stats = summarize_errors([(0.07, 0.04)])
    assert stats['count'] == 1
    assert stats['mean_pos'] == pytest.approx(0.07)
    assert stats['p95_pos'] == pytest.approx(0.07)
    assert stats['p95_yaw'] == pytest.approx(0.04)


def test_summarize_empty():
    stats = summarize_errors([])
    assert stats == {'count': 0, 'mean_pos': None, 'mean_yaw': None,
                     'p95_pos': None, 'p95_yaw': None}
