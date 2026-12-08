"""臂可达优先余量（``reach_margin_m``）单元测试。

背景（派工单 #12 收口）：对接锚点误差实测 0.03~0.055 m，而按 ``reach_r_max``
贴边排站时余量只有约 1 cm，到位后节点掉出可达域 → 机械臂报"够不着"→ 触发
补站 → 补站候选被旋转安全包络/占据栅格否决 → ``plan_stations_failed``。

语义：**目标级**优先余量。每个节点都要求站位留出 ``reach_margin_m``；若某个
节点在所有候选里的最好余量都达不到该值（几何上排不出有余量站位），该节点退回
贴边可达，保证覆盖率不掉（矮台车 M2-2 靠贴边余量 0.00~0.02 m 才凑满 32/32）。
"""
import math
import os

import pytest

from ranger_mini_v3_stationplan.candidates import Target
from ranger_mini_v3_stationplan.config import (PARAM_DEFAULTS,
                                                params_from_mapping)
from ranger_mini_v3_stationplan.geometry import Pose2D
from ranger_mini_v3_stationplan.planner import TaskSpec, plan_stations

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
YAML_PATH = os.path.join(PKG_ROOT, "config", "stationplan.yaml")


def _mapping(**overrides):
    mapping = dict(PARAM_DEFAULTS)
    mapping.update(overrides)
    return mapping


def _plan_single_node(distances, margin):
    """单节点、无栅格、无禁入区的最小规划：返回 PlanResult。"""
    reach, params = params_from_mapping(
        _mapping(candidate_distances=list(distances), reach_margin_m=margin,
                 target_keepout_margin=0.0, target_box_clearance=0.0,
                 rotation_clearance_radius=0.0, rotation_clearance_margin=0.0,
                 bearing_step_deg=360.0))
    node = Target(1, 5.0, 5.0, 0.5)
    task = TaskSpec(map_id="t", frame_id="map", destination=(5.0, 5.0, 0.5),
                    nodes=(node,), destination_yaw=0.0, extent=(0.0, 0.0, 0.0))
    return plan_stations(task, Pose2D(0.0, 0.0, 0.0), reach, params, None)


def _plan_two_nodes(distances, margin):
    """两个节点：节点 1 有充足余量候选，节点 2 只有贴边候选。"""
    reach, params = params_from_mapping(
        _mapping(candidate_distances=list(distances), reach_margin_m=margin,
                 target_keepout_margin=0.0, target_box_clearance=0.0,
                 rotation_clearance_radius=0.0, rotation_clearance_margin=0.0,
                 bearing_step_deg=360.0))
    n1 = Target(1, 5.0, 5.0, 0.5)
    n2 = Target(2, 5.0, 12.0, 0.5)   # 距节点 1 7 m，候选互不干扰
    task = TaskSpec(map_id="t", frame_id="map", destination=(5.0, 5.0, 0.5),
                    nodes=(n1, n2), destination_yaw=0.0,
                    extent=(0.0, 0.0, 0.0))
    return plan_stations(task, Pose2D(0.0, 0.0, 0.0), reach, params, None)


def test_default_margin_is_positive():
    assert PARAM_DEFAULTS["reach_margin_m"] > 0.0


def test_margin_does_not_shrink_reach_model():
    """余量是规划侧的目标级要求，不改可达模型本身（臂判定口径保持一致）。"""
    reach, params = params_from_mapping(_mapping(reach_margin_m=0.05))
    assert reach.r_min == pytest.approx(PARAM_DEFAULTS["reach_r_min"])
    assert reach.r_max == pytest.approx(PARAM_DEFAULTS["reach_r_max"])
    assert params.reach_margin_m == pytest.approx(0.05)


def test_margin_zero_disables_requirement():
    _, params = params_from_mapping(_mapping(reach_margin_m=0.0))
    assert params.reach_margin_m == 0.0


def test_negative_margin_rejected():
    with pytest.raises(ValueError):
        params_from_mapping(_mapping(reach_margin_m=-0.01))


def test_only_marginal_candidate_falls_back():
    """节点只有 r = r_max 贴边候选时：目标级回退，仍要覆盖（不掉覆盖率）。"""
    edge = [PARAM_DEFAULTS["reach_r_max"] + 0.25]      # r = 1.15（贴边）
    res = _plan_single_node(edge, 0.05)
    assert res.ok, res.message
    assert res.coverage == pytest.approx(1.0)


def test_only_too_close_candidate_falls_back():
    """r 落在 r_min 与 r_min+margin 之间且别无选择时，同样回退覆盖。"""
    close = [PARAM_DEFAULTS["reach_r_min"] + 0.03 + 0.25]   # r = 0.43
    res = _plan_single_node(close, 0.05)
    assert res.ok, res.message
    assert res.coverage == pytest.approx(1.0)


def test_required_margin_is_per_target():
    """build_coverage 的 required：有余量候选的目标要求余量，只有贴边候选的目标回退。"""
    from ranger_mini_v3_stationplan.candidates import Candidate
    from ranger_mini_v3_stationplan.planner import build_coverage
    from ranger_mini_v3_stationplan.reach import AnnulusReachModel

    model = AnnulusReachModel(r_min=0.40, r_max=1.15, z_min=-0.20, z_max=1.30,
                              arm_offset_x=0.25)
    # 候选 1 臂基座 (1.25, 0)；候选 2 臂基座 (1.35, 0)
    cands = [Candidate(1.00, 0.0, 0.0, 1, 1.0, 0.0, 0.35, 0.0),
             Candidate(1.10, 0.0, 0.0, 1, 1.0, 0.0, 0.12, 0.0)]
    targets = [Target(1, 2.00, 0.0, 0.6),   # r=0.75/0.65 → 余量充足
               Target(2, 2.38, 0.0, 0.6),   # r=1.13/1.03 → 候选 2 有余量
               Target(3, 2.40, 0.0, 0.6)]   # r=1.15/1.05 → 候选 2 余量 0.10
    matrix, required = build_coverage(cands, targets, model, margin=0.05)
    assert required == [0.05, 0.05, 0.05]
    # 目标 2：候选 1 余量 0.02 < 0.05 不算覆盖，候选 2 余量 0.12 覆盖
    assert matrix[0][1] is False
    assert matrix[1][1] is True


def test_required_margin_falls_back_for_hopeless_target():
    """某目标所有候选都贴边时 required 退回 0，且仍被覆盖。"""
    from ranger_mini_v3_stationplan.candidates import Candidate
    from ranger_mini_v3_stationplan.planner import build_coverage
    from ranger_mini_v3_stationplan.reach import AnnulusReachModel

    model = AnnulusReachModel(r_min=0.40, r_max=1.15, z_min=-0.20, z_max=1.30,
                              arm_offset_x=0.25)
    cands = [Candidate(1.00, 0.0, 0.0, 1, 1.0, 0.0, 0.0, 0.0)]  # 臂基座 (1.25, 0)
    targets = [Target(1, 2.00, 0.0, 0.6),   # r=0.75 → 余量 0.35
               Target(2, 2.40, 0.0, 0.6)]   # r=1.15 → 余量 0.0（贴边）
    matrix, required = build_coverage(cands, targets, model, margin=0.05)
    assert required == [0.05, 0.0]
    assert matrix == [[True, True]]


def test_margin_prefers_station_with_headroom():
    """同时存在贴边与有余量候选时，只选有余量那个。"""
    dists = [PARAM_DEFAULTS["reach_r_max"] + 0.25,       # r = 1.15 贴边
             PARAM_DEFAULTS["reach_r_max"] - 0.10 + 0.25]  # r = 1.05
    res = _plan_single_node(dists, 0.05)
    assert res.ok
    st = res.stations[0]
    arm_base = Pose2D(st.x, st.y, st.yaw).transform_point(0.25, 0.0)
    r = math.hypot(5.0 - arm_base[0], 5.0 - arm_base[1])
    assert r <= PARAM_DEFAULTS["reach_r_max"] - 0.05 + 1e-6


def test_target_level_fallback_keeps_coverage():
    """节点 2 只有贴边候选：有余量要求时仍必须被覆盖（目标级回退）。"""
    dists = [PARAM_DEFAULTS["reach_r_max"] + 0.25]   # 两个节点都只有贴边候选
    res = _plan_two_nodes(dists, 0.05)
    assert res.ok, res.message
    assert res.coverage == pytest.approx(1.0)
    assert res.uncovered_node_ids == []


def test_fallback_only_for_targets_without_headroom():
    """节点 1 有余量候选、节点 2 只有贴边候选：两节点都要覆盖，且节点 1 用有余量站位。"""
    dists = [PARAM_DEFAULTS["reach_r_max"] + 0.25,
             PARAM_DEFAULTS["reach_r_max"] - 0.10 + 0.25]
    res = _plan_two_nodes(dists, 0.05)
    assert res.ok, res.message
    assert res.coverage == pytest.approx(1.0)
    covered = set()
    for st in res.stations:
        covered.update(st.node_ids)
    assert covered == {1, 2}
    for st in res.stations:
        if 1 in st.node_ids:
            arm_base = Pose2D(st.x, st.y, st.yaw).transform_point(0.25, 0.0)
            r = math.hypot(5.0 - arm_base[0], 5.0 - arm_base[1])
            assert r <= PARAM_DEFAULTS["reach_r_max"] - 0.05 + 1e-6


def test_yaml_margin_matches_code():
    yaml = pytest.importorskip("yaml")
    with open(YAML_PATH, "r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    params = data["stationplan_node"]["ros__parameters"]
    assert float(params["reach_margin_m"]) == pytest.approx(
        float(PARAM_DEFAULTS["reach_margin_m"]))


def test_margin_covers_measured_anchor_error():
    """余量不得小于实测锚点误差下限（0.03 m），否则等于没加。"""
    assert PARAM_DEFAULTS["reach_margin_m"] >= 0.03


def test_annulus_not_stricter_than_arm_rule():
    """规划侧标称环不得比机械臂判定更宽，否则会出现"计划说可达、臂说够不着"。"""
    arm = pytest.importorskip(
        "ranger_mini_v3_mission.fake_arm_logic", reason="需要 mission 包")
    cfg = arm.FakeArmConfig()
    assert PARAM_DEFAULTS["reach_r_max"] <= cfg.r_max + 1e-9
    assert PARAM_DEFAULTS["reach_r_min"] >= cfg.r_min - 1e-9
    assert PARAM_DEFAULTS["arm_offset_x"] == pytest.approx(cfg.arm_offset_x)
