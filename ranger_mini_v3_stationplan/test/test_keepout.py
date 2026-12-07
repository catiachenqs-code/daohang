"""目标避让测试：站位与预备位姿的车体不得压在任何目标节点上。

合成数据，非真实钢筋笼尺寸：节点位置是手搭的，只验证几何过滤。
"""
import math

import pytest

from ranger_mini_v3_stationplan.candidates import (CandidateParams, Target,
                                                   generate_candidates)
from ranger_mini_v3_stationplan.geometry import Pose2D, back_off
from ranger_mini_v3_stationplan.reach import AnnulusReachModel

# 可达域放宽，避免可达过滤干扰避让测试（本文件只关心避让）
MODEL = AnnulusReachModel(r_min=0.0, r_max=2.0, z_min=-5.0, z_max=5.0,
                          arm_offset_x=0.25)
A = Target(1, 0.0, 0.0, 0.8)


def _params(**kw):
    base = dict(distances=(0.7,), bearing_start_deg=-180.0,
                bearing_end_deg=180.0, bearing_step_deg=90.0,
                staging_offset=0.6, target_keepout_margin=0.10)
    base.update(kw)
    return CandidateParams(**base)


def _has(cands, x, y, yaw, tol=1e-6):
    return any(abs(c.x - x) < tol and abs(c.y - y) < tol
               and abs(math.remainder(c.yaw - yaw, 2 * math.pi)) < tol
               for c in cands)


def test_single_target_unchanged():
    # 只有 A 时，bearing=180° 的候选 (-0.7, 0) 车头朝 +x，应保留
    cands = generate_candidates([A], MODEL, _params())
    assert len(cands) == 4
    assert _has(cands, -0.7, 0.0, 0.0)


def test_station_body_covering_other_target_is_dropped():
    # B 在 (-0.5, 0)：相对站位 (-0.7, 0, yaw=0) 的 along = +0.2，
    # 落在半长 0.4+0.1 内 → 该站位压在 B 上，必须被剔除
    b = Target(2, -0.5, 0.0, 0.8)
    cands = generate_candidates([A, b], MODEL, _params())
    assert not _has(cands, -0.7, 0.0, 0.0)


def test_staging_body_covering_other_target_is_dropped():
    # B 在 (-1.3, 0)：站位 (-0.7, 0) 的 along = -0.6 > 0.5，站位本身没压 B；
    # 但预备位姿后退 0.6 到 (-1.3, 0)，正好压在 B 上 → 候选必须被剔除
    b = Target(2, -1.3, 0.0, 0.8)
    st = back_off(Pose2D(-0.7, 0.0, 0.0), 0.6)
    assert (st.x, st.y) == pytest.approx((-1.3, 0.0))
    cands = generate_candidates([A, b], MODEL, _params())
    assert not _has(cands, -0.7, 0.0, 0.0)


def test_margin_boundary():
    # 站位 (-0.7, 0, 0)，B 在 along = 0.55：margin=0.10 时半长 0.50 → 不压；
    # margin=0.20 时半长 0.60 → 压
    b = Target(2, -0.7 + 0.55, 0.0, 0.8)
    ok = generate_candidates([A, b], MODEL, _params(target_keepout_margin=0.10))
    bad = generate_candidates([A, b], MODEL, _params(target_keepout_margin=0.20))
    assert _has(ok, -0.7, 0.0, 0.0)
    assert not _has(bad, -0.7, 0.0, 0.0)


def test_all_candidates_clear_all_targets_independent_check():
    # 8×2 合成网格（间距 0.6）：对每个候选独立用矩阵变换复核，
    # 站位与预备位姿的车体矩形（外扩 0.10）内都没有任何节点
    targets = [Target(r * 8 + c + 1, 5.0 + 0.6 * c, 3.0 + 0.6 * r, 0.8)
               for r in range(2) for c in range(8)]
    params = _params(distances=(0.7, 0.9, 1.1), bearing_step_deg=30.0)
    cands = generate_candidates(targets, MODEL, params)
    assert len(cands) > 0
    hl, hw = 0.40 + 0.10, 0.35 + 0.10
    for c in cands:
        for off in (0.0, params.staging_offset):
            px = c.x - math.cos(c.yaw) * off
            py = c.y - math.sin(c.yaw) * off
            for t in targets:
                dx, dy = t.x - px, t.y - py
                along = math.cos(c.yaw) * dx + math.sin(c.yaw) * dy
                across = -math.sin(c.yaw) * dx + math.cos(c.yaw) * dy
                assert not (abs(along) <= hl and abs(across) <= hw), (
                    f"候选 ({c.x:.2f},{c.y:.2f},{c.yaw:.2f}) off={off} 压在节点 {t.node_id}")


def test_negative_margin_rejected():
    with pytest.raises(ValueError):
        _params(target_keepout_margin=-0.01)
