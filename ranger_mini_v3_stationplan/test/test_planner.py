"""规划器测试：覆盖矩阵、贪心选站、TSP 站序、staging 与失败路径。

合成数据，非真实钢筋笼尺寸：节点按固定间距手搭，只验证算法性质。
"""
import itertools
import math

import numpy as np
import pytest

from ranger_mini_v3_stationplan.candidates import Candidate, Target
from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.occupancy import OccupancyGrid2D
from ranger_mini_v3_stationplan.planner import (PlanParams, TaskSpec,
                                                build_coverage, greedy_cover,
                                                order_stations, path_length,
                                                plan_stations)
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

MODEL = AnnulusReachModel(r_min=0.40, r_max=1.00, z_min=-0.10, z_max=1.20,
                          arm_offset_x=0.25)


def cand(x, y, yaw=0.0, penalty=0.0, node_id=0):
    return Candidate(x=x, y=y, yaw=yaw, target_node_id=node_id,
                     distance=1.0, bearing=0.0, reach_margin=0.1,
                     obstacle_penalty=penalty)


def make_grid():
    return OccupancyGrid2D(
        data=np.zeros((200, 200), dtype=np.int8),
        resolution=0.1,
        origin=(-5.0, -5.0),
    )


def set_cell(grid, x, y, value=100):
    col, row = grid.world_to_cell(x, y)
    grid.data[row, col] = value


def test_coverage_matrix():
    targets = [Target(1, 2.0, 0.0, 0.6), Target(2, 2.0, 1.0, 0.6)]
    candidates = [cand(1.0, 0.0), cand(5.0, 0.0)]
    matrix, required = build_coverage(candidates, targets, MODEL)
    # 候选 (1,0)：臂基座 (1.25,0)，到目标1 r=0.75（可达），到目标2 r=1.25（不可达）
    assert matrix == [[True, False], [False, False]]
    assert required == [0.0, 0.0]


def test_greedy_set_cover():
    # 3 个目标；c0 覆盖 {0,1}，c1 覆盖 {1,2}，c2 无新覆盖
    candidates = [cand(1.0, 0.0), cand(2.0, 0.0), cand(3.0, 0.0)]
    matrix = [[True, True, False],
              [False, True, True],
              [False, False, False]]
    chosen, assigned, utilities = greedy_cover(
        candidates, matrix, Pose2D(0, 0, 0), lambda_travel=0.0, mu_obstacle=0.0)
    assert chosen == [0, 1]
    assert assigned == [[0, 1], [2]]
    assert utilities == pytest.approx([2.0, 1.0])


def test_greedy_prefers_short_travel():
    # 两个候选各覆盖一个目标；远处的效用应被 λ 拉低
    candidates = [cand(5.0, 0.0), cand(1.0, 0.0)]
    matrix = [[True, False], [False, True]]
    chosen, _, utilities = greedy_cover(
        candidates, matrix, Pose2D(0, 0, 0),
        lambda_travel=0.3, mu_obstacle=0.0)
    assert chosen[0] == 1
    assert utilities[0] == pytest.approx(1.0 - 0.3 * 1.0)


def test_greedy_penalizes_near_obstacle():
    candidates = [cand(0.1, 0.0, penalty=1.0), cand(1.0, 0.0, penalty=0.0)]
    matrix = [[True, False], [False, True]]
    chosen, _, utilities = greedy_cover(
        candidates, matrix, Pose2D(0, 0, 0),
        lambda_travel=0.3, mu_obstacle=1.0)
    assert chosen[0] == 1
    # 先选 (1,0) 得 1-0.3=0.7；再从 (1,0) 到 (0.1,0) 选近障碍候选：
    # 1 - 0.3*0.9 - 1 = -0.27
    assert utilities == pytest.approx([0.7, -0.27])


def test_greedy_stops_when_no_new_coverage():
    candidates = [cand(1.0, 0.0), cand(2.0, 0.0)]
    matrix = [[True, False], [True, False]]
    chosen, assigned, _ = greedy_cover(
        candidates, matrix, Pose2D(0, 0, 0), 0.0, 0.0)
    assert chosen == [0]
    assert assigned == [[0]]


def test_tsp_not_longer_than_random_mean():
    poses = [Pose2D(0.0, 1.0, 0.0), Pose2D(1.0, 0.0, 0.0),
             Pose2D(0.0, -1.0, 0.0), Pose2D(-1.0, 0.0, 0.0),
             Pose2D(2.0, 0.5, 0.0)]
    start = Pose2D(0.0, 0.0, 0.0)
    order = order_stations(start, poses)
    assert sorted(order) == list(range(len(poses)))
    length = path_length(start, [poses[i] for i in order])

    lengths = [path_length(start, [poses[i] for i in perm])
               for perm in itertools.permutations(range(len(poses)))]
    mean_random = sum(lengths) / len(lengths)
    assert length <= mean_random
    # 同一组点的最近邻顺序长度是 7.4465，2-opt 应把它压到 6.36 左右
    assert length == pytest.approx(6.3607, abs=1e-3)


def test_tsp_trivial_cases():
    start = Pose2D(0.0, 0.0, 0.0)
    assert order_stations(start, []) == []
    assert order_stations(start, [Pose2D(1.0, 0.0, 0.0)]) == [0]


def test_single_target_when_nodes_empty():
    task = TaskSpec(map_id="m", frame_id="map",
                    destination=(2.0, 0.0, 0.6), nodes=())
    result = plan_stations(task, Pose2D(0.0, 0.0, 0.0), MODEL, PlanParams())

    assert result.ok is True
    assert result.strategy == "greedy+tsp"
    assert result.coverage == pytest.approx(1.0)
    assert result.uncovered_node_ids == []
    assert len(result.stations) == 1
    station = result.stations[0]
    # nodes 为空时 Station.node_ids 留空
    assert station.node_ids == ()
    assert station.tol_xy == pytest.approx(0.05)
    assert station.tol_yaw == pytest.approx(0.05)
    assert -math.pi < station.yaw <= math.pi
    assert math.hypot(station.staging_x - station.x,
                      station.staging_y - station.y) == pytest.approx(0.6)
    assert station.staging_yaw == pytest.approx(station.yaw)


def test_multi_node_plan_covers_all_once():
    task = TaskSpec(
        map_id="m", frame_id="map", destination=(2.0, 0.0, 0.6),
        nodes=(Target(1, 2.0, -0.9, 0.6), Target(2, 2.0, -0.3, 0.6),
               Target(3, 2.0, 0.3, 0.6), Target(4, 2.0, 0.9, 0.6)))
    result = plan_stations(task, Pose2D(0.0, 0.0, 0.0), MODEL, PlanParams())

    assert result.ok is True
    assert result.coverage == pytest.approx(1.0)
    assert result.uncovered_node_ids == []
    ids = [i for station in result.stations for i in station.node_ids]
    assert sorted(ids) == [1, 2, 3, 4]
    assert len(ids) == len(set(ids))          # 节点不重复分配
    assert all(s.node_ids for s in result.stations)
    assert result.total_travel_m > 0.0
    assert all(-math.pi < s.yaw <= math.pi for s in result.stations)


def test_partial_coverage_reports_uncovered():
    task = TaskSpec(
        map_id="m", frame_id="map", destination=(2.0, 0.0, 0.6),
        # 目标2 高度 5 m 超出可达域：机器人能开过去，但臂够不到
        nodes=(Target(1, 2.0, 0.0, 0.6), Target(2, 20.0, 0.0, 5.0)))
    result = plan_stations(task, Pose2D(0.0, 0.0, 0.0), MODEL, PlanParams())

    assert result.ok is True
    assert result.coverage == pytest.approx(0.5)
    assert result.uncovered_node_ids == [2]
    ids = [i for s in result.stations for i in s.node_ids]
    assert ids == [1]


def test_unreachable_destination_fails():
    task = TaskSpec(map_id="m", frame_id="map",
                    destination=(2.0, 0.0, 5.0), nodes=())
    result = plan_stations(task, Pose2D(0.0, 0.0, 0.0), MODEL, PlanParams())

    assert result.ok is False
    assert result.stations == []
    assert result.coverage == 0.0
    assert "不可达" in result.message


def test_occupied_destination_fails():
    grid = make_grid()
    set_cell(grid, 2.0, 0.0)
    task = TaskSpec(map_id="m", frame_id="map",
                    destination=(2.0, 0.0, 0.6), nodes=())
    result = plan_stations(task, Pose2D(0.0, 0.0, 0.0), MODEL,
                           PlanParams(), occupancy=grid)

    assert result.ok is False
    assert result.stations == []
    assert "占据" in result.message


def test_deterministic_same_input_same_output():
    task = TaskSpec(
        map_id="m", frame_id="map", destination=(2.0, 0.0, 0.6),
        nodes=(Target(1, 2.0, 0.0, 0.6), Target(2, 2.0, 0.6, 0.6)))
    robot = Pose2D(0.0, 0.0, 0.0)
    first = plan_stations(task, robot, MODEL, PlanParams())
    second = plan_stations(task, robot, MODEL, PlanParams())
    assert first == second
