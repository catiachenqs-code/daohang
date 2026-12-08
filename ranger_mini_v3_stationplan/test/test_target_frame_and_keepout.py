"""T2 目标坐标系规划、目标外包禁入区与可达余量容差单测。"""
import math

import numpy as np
import pytest

from ranger_mini_v3_stationplan.config import params_from_mapping
from ranger_mini_v3_stationplan.geometry import Pose2D, obb_overlaps
from ranger_mini_v3_stationplan.occupancy import (OccupancyGrid2D,
                                                  TransformedOccupancyAdapter)
from ranger_mini_v3_stationplan.planner import (PlanParams, TaskSpec,
                                                derive_station_tolerance,
                                                discretize_target_nodes,
                                                plan_stations)
from ranger_mini_v3_stationplan.reach import AnnulusReachModel


def _assert_clear_of_keepout(station, extent_xy, clearance):
    box_pose = Pose2D(0.0, 0.0, 0.0)
    bhl = 0.5 * extent_xy[0] + clearance
    bhw = 0.5 * extent_xy[1] + clearance
    for pose in (station.nominal_pose, station.staging_pose):
        assert not obb_overlaps(pose, 0.40, 0.35, box_pose, bhl, bhw), (
            f"站位/预备位姿 {pose} 侵入目标禁入区"
        )


def test_vertical_target_in_target_frame_single_station_and_keepout():
    reach, params = params_from_mapping({})
    nodes = discretize_target_nodes("vertical", (0.58, 0.04, 0.60), pitch_x=0.15, pitch_y=0.15)
    task = TaskSpec(
        map_id="rebar_vertical",
        frame_id="target",
        destination=(0.0, 0.0, 0.0),
        extent=(0.58, 0.04, 0.60),
        nodes=nodes,
    )
    result = plan_stations(task, Pose2D(-1.2, 0.0, 0.0), reach, params)
    assert result.ok, result.message
    assert result.frame_id == "target"
    assert result.coverage == pytest.approx(1.0)
    assert len(result.stations) == 1
    assert result.stations[0].tol_xy == pytest.approx(0.08)
    assert result.stations[0].tol_yaw == pytest.approx(0.087266)
    _assert_clear_of_keepout(result.stations[0], (0.58, 0.04), params.candidate.target_box_clearance)


def test_flat_target_in_target_frame_single_station_and_keepout():
    reach, params = params_from_mapping({})
    nodes = discretize_target_nodes("flat", (0.58, 0.58, 0.52), pitch_x=0.15, pitch_y=0.15)
    task = TaskSpec(
        map_id="rebar_flat",
        frame_id="target",
        destination=(0.0, 0.0, 0.52),
        extent=(0.58, 0.58, 0.52),
        nodes=nodes,
    )
    result = plan_stations(task, Pose2D(-1.2, 0.0, 0.0), reach, params)
    assert result.ok, result.message
    assert result.frame_id == "target"
    assert result.coverage == pytest.approx(1.0)
    # 默认 reach_margin_m=0.05：16 个节点不再由单站贴边覆盖，改为 2 站，
    # 换取每站可达余量 >= 0.05 m（见 test_reach_margin.py）。
    assert 1 <= len(result.stations) <= 2
    for st in result.stations:
        _assert_clear_of_keepout(st, (0.58, 0.58), params.candidate.target_box_clearance)


def test_flat_target_single_station_when_reach_margin_disabled():
    """关闭可达余量（0）时退回旧行为：单站贴边覆盖 16 个节点。"""
    reach, params = params_from_mapping({"reach_margin_m": 0.0})
    nodes = discretize_target_nodes("flat", (0.58, 0.58, 0.52), pitch_x=0.15, pitch_y=0.15)
    task = TaskSpec(
        map_id="rebar_flat",
        frame_id="target",
        destination=(0.0, 0.0, 0.52),
        extent=(0.58, 0.58, 0.52),
        nodes=nodes,
    )
    result = plan_stations(task, Pose2D(-1.2, 0.0, 0.0), reach, params)
    assert result.ok, result.message
    assert result.coverage == pytest.approx(1.0)
    assert len(result.stations) == 1


def test_tolerance_derived_from_reach_margin_and_large_target_multi_station():
    reach = AnnulusReachModel(r_min=0.40, r_max=1.15, z_min=-0.20, z_max=1.30, arm_offset_x=0.25)
    params = PlanParams(tol_xy=0.08, tol_yaw=math.radians(5.0), tol_from_reach_margin=True)
    nodes = discretize_target_nodes("vertical", (2.20, 0.04, 0.60), pitch_x=0.25, pitch_y=0.25)
    task = TaskSpec(
        map_id="big_cage",
        frame_id="target",
        destination=(0.0, 0.0, 0.0),
        extent=(2.20, 0.04, 0.60),
        nodes=nodes,
    )
    result = plan_stations(task, Pose2D(0.0, -1.3, math.pi / 2), reach, params)
    assert result.ok, result.message
    assert len(result.stations) >= 2
    assert result.coverage == pytest.approx(1.0)
    for st in result.stations:
        _assert_clear_of_keepout(st, (2.20, 0.04), params.candidate.target_box_clearance)
        assert params.tol_xy_min <= st.tol_xy <= params.tol_xy
        assert params.tol_yaw_min <= st.tol_yaw <= params.tol_yaw
    # 边际站点余量小，应推出比 params.tol_xy 更紧的容差
    tight_tol, _ = derive_station_tolerance(
        Pose2D(-1.35, 0.0, 0.0), [nodes[0]], reach, params
    )
    assert tight_tol < params.tol_xy


def test_transformed_occupancy_adapter_blocks_wall_in_target_frame():
    # map 系里在 x in [3.0, 4.0] 放墙；target 原点在 map=(2.0, 0.0, 0.0)
    grid = OccupancyGrid2D(
        data=np.zeros((40, 40), dtype=np.int8),
        resolution=0.25,
        origin=(0.0, -5.0),
    )
    for col in range(12, 17):
        grid.data[:, col] = 100
    adapter = TransformedOccupancyAdapter(grid, Pose2D(2.0, 0.0, 0.0))
    # target 系下 x=+1.2 对应 map 系 x=3.2（在墙里），x=-1.2 对应 map 系 x=0.8（空闲）
    assert not adapter.is_free_point(1.2, 0.0)
    assert adapter.is_free_point(-1.2, 0.0)
