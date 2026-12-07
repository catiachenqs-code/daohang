"""标签几何往返一致性单测。"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking import tag_geometry as tg  # noqa: E402


def _pose_matrix(x, y, yaw, z=0.0):
    m = np.eye(4)
    c, s = np.cos(yaw), np.sin(yaw)
    m[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    m[:3, 3] = [x, y, z]
    return m


def test_roundtrip_random_cases():
    rng = np.random.default_rng(123)
    for _ in range(20):
        T_base_cam = _pose_matrix(*rng.uniform(-0.5, 0.5, 2),
                                  rng.uniform(-np.pi, np.pi), 0.2)
        T_cam_tag = _pose_matrix(*rng.uniform(-1.0, 1.0, 2),
                                 rng.uniform(-np.pi, np.pi), 0.5)
        T_station_tag = _pose_matrix(*rng.uniform(-3.0, 3.0, 2),
                                     rng.uniform(-np.pi, np.pi), 0.0)
        pose = tg.base_pose_in_station(T_base_cam, T_cam_tag, T_station_tag)
        recovered = tg.tag_from_station_pose(T_base_cam, T_station_tag, pose)
        # base 位姿只在平面内表达，往返应精确复现标签的 x/y/yaw（z 不参与）
        got = tg.pose_from_matrix(recovered)
        want = tg.pose_from_matrix(T_cam_tag)
        assert np.allclose(got, want, atol=1e-9)


def test_known_configuration():
    # base 在站位原点、朝 +x；相机在 base 前方 0.3 m、高 0.5 m；
    # 标签在相机正前方 1 m、与相机同向。
    T_base_cam = _pose_matrix(0.3, 0.0, 0.0, 0.5)
    T_cam_tag = _pose_matrix(1.0, 0.0, 0.0, 0.0)
    T_station_tag = np.eye(4)
    # 标签在站位 (1.3, 0)，base 在站位 (-1.3, 0) 且朝 +x
    pose = tg.base_pose_in_station(T_base_cam, T_cam_tag, T_station_tag)
    assert pose[0] == pytest.approx(-1.3, abs=1e-12)
    assert pose[1] == pytest.approx(0.0, abs=1e-12)
    assert pose[2] == pytest.approx(0.0, abs=1e-12)


def test_bad_transform_rejected():
    with pytest.raises(ValueError):
        tg.pose_from_matrix(np.eye(3))
    bad = np.eye(4)
    bad[3, 0] = 1.0
    with pytest.raises(ValueError):
        tg.pose_from_matrix(bad)
