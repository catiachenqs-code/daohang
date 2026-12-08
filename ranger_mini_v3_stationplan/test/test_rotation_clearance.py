"""派工单 #12 路线 1：原地旋转安全包络（rotation clearance）测试。

背景：对接精对准阶段车体可能原地转向，碰撞监控的停车多边形 PolygonStop
（x∈[-0.45,0.48], y∈[-0.38,0.38]，外接圆半径 0.6124 m）比 stationplan 的
footprint（0.40×0.35）更大，且随朝向扫出整个外接圆。#11 实跑中站 3 距最近
角墩外角仅 0.5675 m < 0.6124 m，被持续 PolygonStop 卡死 19 s。

几何约定（本文件统一）：目标物理外廓取半宽 b=0.20 的轴对齐矩形，
禁入区 = b + target_box_clearance(0.12) = 0.32。
车体半长 0.40：站位距原点 d 时，静态矩形检查要求 d - 0.40 >= 0.32 → d >= 0.72；
旋转包络要求 d - b >= 0.6124 + 0.04 = 0.6524 → d >= 0.8524。
因此 d=0.85 只会被旋转包络剔除，d=0.95 两者都通过。
"""
import math
import os

import pytest

from ranger_mini_v3_stationplan.candidates import (CandidateParams, Target,
                                                   generate_candidates)
from ranger_mini_v3_stationplan.geometry import (Pose2D, back_off,
                                                 point_to_obb_distance)
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

# 可达域放宽，避免可达过滤干扰本文件关心的旋转包络
MODEL = AnnulusReachModel(r_min=0.0, r_max=2.0, z_min=-5.0, z_max=5.0,
                          arm_offset_x=0.25)
A = Target(1, 0.0, 0.0, 0.5)
OUTLINE = (Pose2D(0.0, 0.0, 0.0), 0.20, 0.20)
RADIUS = 0.6124   # PolygonStop 外接圆半径
MARGIN = 0.04
NEED = RADIUS + MARGIN


def _params(**kw):
    base = dict(distances=(0.85, 0.95),
                bearing_start_deg=-180.0, bearing_end_deg=180.0,
                bearing_step_deg=90.0, staging_offset=0.60,
                target_keepout_margin=0.10, target_box_clearance=0.12,
                rotation_clearance_radius=RADIUS,
                rotation_clearance_margin=MARGIN)
    base.update(kw)
    return CandidateParams(**base)


def _has(cands, x, y, tol=1e-6):
    return any(abs(c.x - x) < tol and abs(c.y - y) < tol for c in cands)


def test_point_to_obb_distance_signs():
    box = Pose2D(0.0, 0.0, 0.0)
    assert point_to_obb_distance(0.0, 0.0, box, 0.36, 0.36) < 0.0
    assert point_to_obb_distance(0.36 + 0.5, 0.0, box, 0.36, 0.36) == \
        pytest.approx(0.5)
    d = point_to_obb_distance(0.36 + 0.3, 0.36 + 0.4, box, 0.36, 0.36)
    assert d == pytest.approx(math.hypot(0.3, 0.4))


def test_static_keepout_alone_keeps_d085():
    """对照：关掉旋转包络时 d=0.85（静态检查刚好通过）应保留。"""
    cands = generate_candidates([A], MODEL,
                               _params(rotation_clearance_radius=0.0,
                                       rotation_clearance_margin=0.0),
                               None, target_obb=OUTLINE)
    assert _has(cands, 0.85, 0.0)


def test_close_station_rejected_only_by_rotation_sweep():
    """d=0.85：到物理外廓 0.65 m < 0.6524 m，必须被旋转包络剔除。"""
    cands = generate_candidates([A], MODEL, _params(), None, target_obb=OUTLINE)
    assert not _has(cands, 0.85, 0.0)


def test_far_station_kept():
    """d=0.95：到物理外廓 0.75 m >= 0.6524 m，保留。"""
    cands = generate_candidates([A], MODEL, _params(), None, target_obb=OUTLINE)
    assert _has(cands, 0.95, 0.0)


def test_rotation_sweep_measured_against_outline_not_keepout():
    """度量对象是物理外廓（extent），不是再外扩 target_box_clearance 的禁入区。

    d=0.95：到外廓 0.75 m（>= 0.6524，保留）；若按禁入区（0.20+0.12=0.32）
    度量则只有 0.63 m（< 0.6524，会被误剔除 → M2-2 覆盖率会被拉低）。
    """
    cands = generate_candidates([A], MODEL, _params(), None, target_obb=OUTLINE)
    assert _has(cands, 0.95, 0.0)
    # 同一站位按禁入区度量确实不达标，证明上面的保留来自"按外廓度量"
    assert point_to_obb_distance(0.95, 0.0, OUTLINE[0], 0.32, 0.32) < NEED


def test_m2_1_like_station_rejected():
    """M2-1 同型：外廓 ±0.36，站位距原点 0.95 → 到外廓 0.59 m < 0.6524，剔除。

    这正是 #11 实跑被 PolygonStop 卡死的那类站位（0.5675 m）。
    """
    outline = (Pose2D(0.0, 0.0, 0.0), 0.36, 0.36)
    cands = generate_candidates([A], MODEL, _params(distances=(0.95,)),
                               None, target_obb=outline)
    assert not _has(cands, 0.95, 0.0)


def test_staging_pose_also_checked():
    """预备位姿同样受旋转包络约束。

    yaw_bias=180° 时车头背对目标，预备位姿向目标方向后退：
    站位 d=1.25（到外廓 1.05 m，通过），预备位姿 x=0.80
    （静态检查通过：0.80-0.40=0.40 >= 0.32；旋转包络不通过：0.80-0.20=0.60 < 0.6524）。
    """
    params = _params(distances=(1.25,), staging_offset=0.45, yaw_bias_deg=180.0)
    cands = generate_candidates([A], MODEL, params, None, target_obb=OUTLINE)
    # bearing=0 -> yaw = normalize(0 + pi + pi) = 0（车头朝 +x，背对目标）
    assert not any(abs(c.x - 1.25) < 1e-6 for c in cands)


def test_staging_pose_passes_when_far_enough():
    """同上车头背对目标，但预备位姿退得足够远时保留。"""
    params = _params(distances=(1.25,), staging_offset=0.20, yaw_bias_deg=180.0)
    cands = generate_candidates([A], MODEL, params, None, target_obb=OUTLINE)
    assert any(abs(c.x - 1.25) < 1e-6 for c in cands)


def test_node_points_also_respected_without_extent():
    """无 extent（target_obb=None）时仍按节点点约束旋转包络。"""
    cands = generate_candidates([A], MODEL, _params(distances=(0.60,)),
                               None, target_obb=None)
    assert not _has(cands, 0.60, 0.0)
    cands_ok = generate_candidates([A], MODEL, _params(distances=(0.70,)),
                                  None, target_obb=None)
    assert _has(cands_ok, 0.70, 0.0)


def test_margin_is_added_to_radius():
    """margin 参与判定：radius 0.6124 + margin 0.10 -> 需求 0.7124。"""
    params = _params(distances=(0.95,), rotation_clearance_margin=0.10)
    cands = generate_candidates([A], MODEL, params, None, target_obb=OUTLINE)
    # 0.95-0.20 = 0.75 >= 0.7124 -> 仍保留
    assert _has(cands, 0.95, 0.0)
    params2 = _params(distances=(0.95,), rotation_clearance_margin=0.16)
    cands2 = generate_candidates([A], MODEL, params2, None, target_obb=OUTLINE)
    # 0.75 < 0.7724 -> 剔除
    assert not _has(cands2, 0.95, 0.0)


def test_negative_rotation_params_rejected():
    with pytest.raises(ValueError):
        _params(rotation_clearance_radius=-0.01)
    with pytest.raises(ValueError):
        _params(rotation_clearance_margin=-0.01)


def test_back_off_helper_unchanged():
    """回归：back_off 语义未被本轮改动影响。"""
    st = back_off(Pose2D(1.0, 0.0, 0.0), 0.6)
    assert (st.x, st.y, st.yaw) == pytest.approx((0.4, 0.0, 0.0))


def test_yaml_radius_covers_collision_monitor_stop_polygon():
    """stationplan.yaml 的旋转半径不得小于碰撞监控 PolygonStop 的外接圆半径。

    跨包守卫：直接读 ranger_mini_v3_sim_ext 的 collision_monitor_params.yaml；
    文件缺失时退化为与文档常量 hypot(0.48, 0.38) 比较（不 skip，保持零跳过门禁）。
    """
    import yaml

    from ranger_mini_v3_stationplan.config import PARAM_DEFAULTS

    pkg_root = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    with open(os.path.join(pkg_root, "config", "stationplan.yaml"),
              "r", encoding="utf-8") as fh:
        params = yaml.safe_load(fh)["stationplan_node"]["ros__parameters"]
    radius = float(params["rotation_clearance_radius"])
    assert radius == pytest.approx(
        float(PARAM_DEFAULTS["rotation_clearance_radius"]))

    cm_path = os.path.join(pkg_root, "..", "ranger_mini_v3_sim_ext", "config",
                           "collision_monitor_params.yaml")
    stop_radius = math.hypot(0.48, 0.38)
    if os.path.exists(cm_path):
        with open(cm_path, "r", encoding="utf-8") as fh:
            cm = yaml.safe_load(fh)
        node_key = next(iter(cm))
        pts = cm[node_key]["ros__parameters"]["PolygonStop"]["points"]
        stop_radius = max(math.hypot(float(pts[i]), float(pts[i + 1]))
                          for i in range(0, len(pts), 2))
    assert radius >= stop_radius - 1e-9, (
        "rotation_clearance_radius=%.4f 小于 PolygonStop 外接圆半径 %.4f"
        % (radius, stop_radius))
    assert float(params["rotation_clearance_margin"]) > 0.0
