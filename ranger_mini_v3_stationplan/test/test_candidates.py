"""候选采样测试。

合成数据，非真实钢筋笼尺寸：目标点、距离环、障碍格都是手搭的，
只用来验证采样/过滤几何，不代表现场尺度。
"""
import math

import numpy as np
import pytest

from ranger_mini_v3_stationplan.candidates import (CandidateParams, Target,
                                                   generate_candidates)
from ranger_mini_v3_stationplan.geometry import Pose2D, angle_diff, back_off
from ranger_mini_v3_stationplan.occupancy import OccupancyGrid2D
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

MODEL = AnnulusReachModel(r_min=0.40, r_max=1.00, z_min=-0.10, z_max=1.20,
                          arm_offset_x=0.25)
TARGET = Target(1, 2.0, 0.0, 0.6)
# 四个方位（-180/-90/0/90 度）、两个距离，共 8 个候选
PARAMS = CandidateParams(distances=(0.7, 0.9),
                         bearing_start_deg=-180.0,
                         bearing_end_deg=180.0,
                         bearing_step_deg=90.0)


def make_grid():
    return OccupancyGrid2D(
        data=np.zeros((200, 200), dtype=np.int8),
        resolution=0.1,
        origin=(-5.0, -5.0),
    )


def set_cell(grid, x, y, value=100):
    col, row = grid.world_to_cell(x, y)
    grid.data[row, col] = value


def test_candidate_count_and_heading():
    cands = generate_candidates([TARGET], MODEL, PARAMS)
    assert len(cands) == 8
    for cand in cands:
        # 车头必须指向目标
        want = math.atan2(TARGET.y - cand.y, TARGET.x - cand.x)
        assert angle_diff(cand.yaw, want) == pytest.approx(0.0, abs=1e-9)
        assert -math.pi < cand.yaw <= math.pi


def test_candidate_distances_are_base_link_to_target():
    cands = generate_candidates([TARGET], MODEL, PARAMS)
    distances = sorted({round(c.distance, 6) for c in cands})
    assert distances == [0.7, 0.9]
    # bearing=0（站位在目标 +X 侧）的两个候选坐标
    near = [c for c in cands if abs(c.x - 2.7) < 1e-9 and abs(c.y) < 1e-9][0]
    assert near.yaw == pytest.approx(math.pi)


def test_too_close_candidates_filtered_by_reach():
    params = CandidateParams(distances=(0.3,), bearing_step_deg=90.0)
    # 站位距目标 0.3 m，臂基座又前伸 0.25 m，臂距只有 0.05 m < r_min
    assert generate_candidates([TARGET], MODEL, params) == []


def test_yaw_bias_applied():
    params = CandidateParams(distances=(0.7,), bearing_start_deg=0.0,
                             bearing_end_deg=90.0, bearing_step_deg=90.0,
                             yaw_bias_deg=10.0)
    cands = generate_candidates([TARGET], MODEL, params)
    assert len(cands) == 1
    want = math.atan2(TARGET.y - cands[0].y, TARGET.x - cands[0].x)
    assert angle_diff(cands[0].yaw, want) == pytest.approx(math.radians(10.0))


def test_nominal_footprint_blocks_candidates():
    grid = make_grid()
    # 障碍格中心 (2.75, 0.05) 落在 bearing=0 的两个候选 footprint 内
    set_cell(grid, 2.75, 0.05)
    cands = generate_candidates([TARGET], MODEL, PARAMS, grid)
    assert len(cands) == 6
    assert all(not (c.x > 2.5 and abs(c.y) < 1e-9) for c in cands)


def test_staging_footprint_blocks_candidates():
    grid = make_grid()
    set_cell(grid, 0.7, 0.05)
    # 该障碍不在 bearing=180 候选名义位姿内，但在其 staging 位姿内
    assert grid.is_free_footprint(1.3, 0.0, 0.0) is True
    assert grid.is_free_footprint(0.7, 0.0, 0.0) is False

    cands = generate_candidates([TARGET], MODEL, PARAMS, grid)
    assert len(cands) == 6
    assert all(not (c.x < 1.5 and abs(c.y) < 1e-9) for c in cands)


def test_both_filters_combined():
    grid = make_grid()
    set_cell(grid, 2.75, 0.05)   # 名义位姿
    set_cell(grid, 0.7, 0.05)    # staging 位姿
    cands = generate_candidates([TARGET], MODEL, PARAMS, grid)
    # 只剩 ±90° 方位、两个距离
    assert len(cands) == 4
    assert sorted({round(abs(c.y), 6) for c in cands}) == [0.7, 0.9]


def test_staging_offset_geometry():
    cands = generate_candidates([TARGET], MODEL, PARAMS)
    for cand in cands:
        staging = back_off(Pose2D(cand.x, cand.y, cand.yaw), 0.6)
        assert staging.x == pytest.approx(
            cand.x - 0.6 * math.cos(cand.yaw))
        assert staging.y == pytest.approx(
            cand.y - 0.6 * math.sin(cand.yaw))
        assert math.hypot(staging.x - cand.x,
                          staging.y - cand.y) == pytest.approx(0.6)
