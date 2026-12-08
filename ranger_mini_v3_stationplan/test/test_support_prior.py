"""支撑外廓先验（``support_prior_topic`` / ``support_outer_half``）测试。

背景：任务 ``extent`` 只写网片本体（如 ±0.29）时，物理障碍外廓其实由角墩外沿
（±0.36）决定。stationplan 订阅可选 latched ``/target_support_prior`` 后，
原地旋转安全包络按 ``max(extent/2, support.outer_half)`` 度量，避免放出贴角墩的站位。
"""
import math

import pytest

from ranger_mini_v3_stationplan.candidates import (CandidateParams, Target,
                                                   generate_candidates)
from ranger_mini_v3_stationplan.config import PARAM_DEFAULTS
from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.planner import TaskSpec, plan_stations
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

MODEL = AnnulusReachModel(r_min=0.0, r_max=2.0, z_min=-5.0, z_max=5.0,
                          arm_offset_x=0.25)
A = Target(1, 0.0, 0.0, 0.5)
# 任务 extent 只写网片本体 ±0.20；角墩外沿 ±0.36
MESH_ONLY = (Pose2D(0.0, 0.0, 0.0), 0.20, 0.20)
RADIUS = 0.6124
MARGIN = 0.04
NEED = RADIUS + MARGIN


def _params(**kw):
    base = dict(distances=(0.85, 0.95, 1.10),
                bearing_start_deg=-180.0, bearing_end_deg=180.0,
                bearing_step_deg=90.0, staging_offset=0.60,
                target_keepout_margin=0.10, target_box_clearance=0.12,
                rotation_clearance_radius=RADIUS,
                rotation_clearance_margin=MARGIN)
    base.update(kw)
    return CandidateParams(**base)


def _dists(cands):
    return sorted(round(math.hypot(c.x, c.y), 4) for c in cands)


def test_support_prior_topic_param_declared():
    assert PARAM_DEFAULTS["support_prior_topic"] == "/target_support_prior"


def test_without_support_prior_near_station_kept():
    """只按 extent（±0.20）度量时，d=0.85 距外廓 0.65 m 仍被剔除（对照基准）。"""
    cands = generate_candidates([A], MODEL, _params(), None,
                               target_obb=MESH_ONLY)
    assert 0.85 not in _dists(cands)


def test_support_outer_half_widens_physical_outline():
    """传入角墩外沿 ±0.36 后，d=0.95（距角墩外廓 0.59 m < 0.6524）必须被剔除。"""
    cands_plain = generate_candidates([A], MODEL, _params(), None,
                                     target_obb=MESH_ONLY)
    cands_support = generate_candidates([A], MODEL, _params(), None,
                                       target_obb=MESH_ONLY,
                                       support_outer_half=(0.36, 0.36))
    assert 0.95 in _dists(cands_plain)
    assert 0.95 not in _dists(cands_support)
    # 更远的 d=1.10（距 ±0.36 外廓 0.74 m）仍保留
    assert 1.10 in _dists(cands_support)


def test_support_outer_half_never_shrinks_outline():
    """支撑外廓比 extent 小时不收紧：取 max(extent/2, support)。"""
    cands = generate_candidates([A], MODEL, _params(), None,
                               target_obb=(Pose2D(0.0, 0.0, 0.0), 0.36, 0.36),
                               support_outer_half=(0.10, 0.10))
    assert _dists(cands) == _dists(generate_candidates(
        [A], MODEL, _params(), None,
        target_obb=(Pose2D(0.0, 0.0, 0.0), 0.36, 0.36)))


def test_plan_stations_passes_support_outer_half():
    """plan_stations 透传 support_outer_half：近站被剔除后仍能排出远站。"""
    from ranger_mini_v3_stationplan.planner import PlanParams

    task = TaskSpec(map_id="t", frame_id="map", destination=(0.0, 0.0, 0.5),
                    nodes=(A,), destination_yaw=0.0, extent=(0.40, 0.40, 0.5))
    params = PlanParams(candidate=_params())
    res = plan_stations(task, Pose2D(3.0, 0.0, 0.0), MODEL, params, None,
                        support_outer_half=(0.36, 0.36))
    assert res.ok, res.message
    for st in res.stations:
        d = math.hypot(st.x, st.y)
        # 到 ±0.36 外廓的距离（轴对齐近似）
        assert d - 0.36 >= NEED - 1e-6


def test_plan_stations_without_support_prior_unchanged():
    """不传 support_outer_half 时行为与旧版一致（向后兼容）。"""
    from ranger_mini_v3_stationplan.planner import PlanParams

    task = TaskSpec(map_id="t", frame_id="map", destination=(0.0, 0.0, 0.5),
                    nodes=(A,), destination_yaw=0.0, extent=(0.40, 0.40, 0.5))
    params = PlanParams(candidate=_params())
    res = plan_stations(task, Pose2D(3.0, 0.0, 0.0), MODEL, params, None)
    assert res.ok, res.message


def test_yaml_declares_support_prior_topic():
    import os

    import yaml

    root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    with open(os.path.join(root, "config", "stationplan.yaml"), "r",
              encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    params = data["stationplan_node"]["ros__parameters"]
    assert params["support_prior_topic"] == PARAM_DEFAULTS["support_prior_topic"]


def test_mission_publishes_same_topic_name():
    """跨包守卫：stationplan 订阅的话题名必须与 mission 发布的一致。"""
    import os

    import yaml

    root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    for name in ("real_stack_params.yaml", "mock_stack_params.yaml"):
        path = os.path.join(root, "ranger_mini_v3_mission", "config", name)
        if not os.path.exists(path):
            continue
        with open(path, "r", encoding="utf-8") as handle:
            text = handle.read()
        assert PARAM_DEFAULTS["support_prior_topic"] in text, (
            "%s 未声明 support_prior_topic=%s"
            % (name, PARAM_DEFAULTS["support_prior_topic"]))
