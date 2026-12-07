"""AprilTag 相对位姿：合成数据往返、标签筛选、无检测不发布。

执行安排 P2 的验收：已知位姿 -> 投影 -> 反解，误差小于 1e-6 m；
空输入不产生位姿。标签尺寸/贴装位姿都是占位假设值。
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking.apriltag_pose import (  # noqa: E402
    TagDetection, TagPoseEstimator, base_pose_from_detection,
    default_tag_frame, detection_from_base_pose, quaternion_from_matrix,
    rotation_from_quaternion, transform_from_pose, transform_from_xyz_rpy)

# 假设值：相机在 base_link 前 0.25 m、高 0.30 m，朝前
T_BASE_CAM = transform_from_xyz_rpy(0.25, 0.0, 0.30, 0.0, 0.0, 0.0)
# 假设值：标签贴在站位系 (0, 0.5, 0)，绕 z 转 0.3 rad
T_STATION_TAG = transform_from_xyz_rpy(0.0, 0.5, 0.0, 0.0, 0.0, 0.3)


def _estimator(**kwargs):
    params = dict(tag_id=0, min_decision_margin=0.0)
    params.update(kwargs)
    return TagPoseEstimator(T_BASE_CAM, T_STATION_TAG, **params)


def test_round_trip_error_below_1e_6():
    """已知 base 位姿 -> 投影成检测 -> 反解回来，误差 < 1e-6。"""
    truth = [0.05, -0.02, 0.01]
    detection = detection_from_base_pose(truth, T_BASE_CAM, T_STATION_TAG)
    result = _estimator().estimate([detection])
    assert result is not None
    pose, _, _ = result
    assert abs(pose[0] - truth[0]) < 1e-6
    assert abs(pose[1] - truth[1]) < 1e-6
    assert abs(pose[2] - truth[2]) < 1e-6


def test_round_trip_several_poses():
    for truth in ([0.0, 0.0, 0.0], [0.2, 0.15, -0.4], [-0.1, -0.25, math.pi / 2]):
        detection = detection_from_base_pose(truth, T_BASE_CAM, T_STATION_TAG)
        pose = _estimator().estimate([detection])[0]
        assert np.allclose(pose, truth, atol=1e-6), (pose, truth)


def test_no_detections_returns_none():
    """没有检测时不得给出位姿（对接器会按相对源无效回退 TF）。"""
    assert _estimator().estimate([]) is None
    assert _estimator().estimate(None) is None


def test_tag_id_filter():
    detection = detection_from_base_pose([0.0, 0.0, 0.0], T_BASE_CAM,
                                         T_STATION_TAG, tag_id=7)
    assert _estimator(tag_id=0).estimate([detection]) is None
    assert _estimator(tag_id=7).estimate([detection]) is not None
    assert _estimator(tag_id=-1).estimate([detection]) is not None


def test_low_decision_margin_rejected():
    detection = detection_from_base_pose([0.0, 0.0, 0.0], T_BASE_CAM,
                                         T_STATION_TAG, decision_margin=5.0)
    assert _estimator(min_decision_margin=30.0).estimate([detection]) is None
    assert _estimator(min_decision_margin=1.0).estimate([detection]) is not None


def test_picks_highest_decision_margin():
    weak = detection_from_base_pose([0.30, 0.0, 0.0], T_BASE_CAM,
                                    T_STATION_TAG, decision_margin=40.0)
    strong = detection_from_base_pose([0.10, 0.0, 0.0], T_BASE_CAM,
                                      T_STATION_TAG, decision_margin=90.0)
    pose = _estimator(min_decision_margin=30.0).estimate([weak, strong])[0]
    assert abs(pose[0] - 0.10) < 1e-6


def test_covariance_passthrough():
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.04, 0.02, 0.01
    detection = TagDetection(tag_id=0, decision_margin=100.0, covariance=cov,
                             position=(0.0, 0.0, 0.5),
                             quaternion=(0.0, 0.0, 0.0, 1.0))
    _, var_xy, var_yaw = _estimator().estimate([detection])
    assert var_xy == pytest.approx(0.03)
    assert var_yaw == pytest.approx(0.01)


def test_default_variance_when_covariance_missing():
    detection = detection_from_base_pose([0.0, 0.0, 0.0], T_BASE_CAM,
                                         T_STATION_TAG)
    _, var_xy, var_yaw = _estimator(default_var_xy=0.0009,
                                    default_var_yaw=0.0016).estimate(
                                        [detection])
    assert var_xy == pytest.approx(0.0009)
    assert var_yaw == pytest.approx(0.0016)


def test_degenerate_quaternion_returns_none():
    bad = TagDetection(tag_id=0, decision_margin=100.0,
                       position=(0.0, 0.0, 0.5),
                       quaternion=(0.0, 0.0, 0.0, 0.0))
    assert _estimator().estimate([bad]) is None


def test_transform_from_xyz_rpy_numbers():
    """绕 z 转 90°：base 系的 (1,0) 到站位系是 (0,1)。"""
    T = transform_from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, math.pi / 2)
    p = T @ np.array([1.0, 0.0, 0.0, 1.0])
    assert p[0] == pytest.approx(0.0, abs=1e-12)
    assert p[1] == pytest.approx(1.0, abs=1e-12)


def test_quaternion_round_trip():
    T = transform_from_xyz_rpy(1.0, -2.0, 0.5, 0.1, -0.2, 0.3)
    q = quaternion_from_matrix(T)
    assert np.allclose(rotation_from_quaternion(q), T[:3, :3], atol=1e-12)


def test_transform_from_pose_matches_matrix():
    detection = detection_from_base_pose([0.1, 0.2, 0.3], T_BASE_CAM,
                                         T_STATION_TAG)
    T = transform_from_pose(detection.position, detection.quaternion)
    pose = base_pose_from_detection(detection, T_BASE_CAM, T_STATION_TAG)
    assert np.allclose(pose, [0.1, 0.2, 0.3], atol=1e-6)
    assert np.allclose(T[3], [0.0, 0.0, 0.0, 1.0])


def test_default_tag_frame():
    assert default_tag_frame("36h11", 0) == "tag36h11:0"
    assert default_tag_frame("tag36h11", 7) == "tag36h11:7"
    assert default_tag_frame("", 3, fallback_family="tag36h11") == "tag36h11:3"
