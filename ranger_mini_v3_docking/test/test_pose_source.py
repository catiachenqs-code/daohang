"""位姿来源抽象与多来源融合单测。

覆盖执行安排 P1 的四条验收：
1. 只有 TF —— 与单来源 ``PoseFuser`` 逐字段一致；
2. 只有相对源 —— 直接用相对源结果；
3. 两者冲突（位置偏差 0.1 m）—— 按方差加权，相对源占优，断言具体数值；
4. 相对源中途丢失 —— 过期后回退到 TF。
"""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking.pose_fusion import PoseFuser  # noqa: E402
from ranger_mini_v3_docking.pose_source import (  # noqa: E402
    SOURCE_RELATIVE, SOURCE_TF, MultiSourceFuser, frame_pose_to_station,
    station_pose_to_frame, variance_from_covariance)

# 与 config/docking.yaml 保持一致的先验
TF_PRIOR = (0.01, 0.0025)
REL_PRIOR = (0.0004, 0.0004)


def _fuser(min_frames=4, stale_s=0.5, window_s=1.0):
    return PoseFuser(window_s=window_s, min_frames=min_frames,
                     stale_s=stale_s, min_gate_m=0.02)


def _feed(fuser, source, t0, poses, dt=0.05, var_xy=None, var_yaw=None):
    for i, p in enumerate(poses):
        fuser.add(source, t0 + i * dt, p, var_xy=var_xy, var_yaw=var_yaw)


def test_only_tf_matches_single_source_fuser():
    """只有 TF 时，多来源融合必须与单来源融合逐字段一致。"""
    samples = [[1.0, 2.0, 0.10], [1.001, 1.999, 0.101], [0.999, 2.002, 0.099],
               [1.002, 2.001, 0.100], [9.0, -5.0, 2.0]]  # 最后一帧是离群
    single = _fuser()
    for i, p in enumerate(samples):
        single.add(i * 0.05, p)
    expected = single.fuse(0.20)

    multi = MultiSourceFuser({SOURCE_TF: _fuser()}, priors={SOURCE_TF: TF_PRIOR})
    for i, p in enumerate(samples):
        multi.add(SOURCE_TF, i * 0.05, p)
    got = multi.fuse(0.20)

    assert got.valid
    assert got.source == SOURCE_TF
    assert got.n_sources == 1
    assert got.weights == {SOURCE_TF: 1.0}
    assert np.array_equal(got.pose, expected.pose)
    assert got.pos_dispersion == expected.pos_dispersion
    assert got.yaw_dispersion == expected.yaw_dispersion
    assert got.age == expected.age
    assert got.n_frames == expected.n_frames
    assert got.n_raw == expected.n_raw


def test_multi_source_drives_sequencer_out_of_settling():
    """MultiEstimate 必须携带 n_frames，否则 DockingSequencer 会卡死在 SETTLING。"""
    from ranger_mini_v3_docking.controller import DockingController
    from ranger_mini_v3_docking.sequencer import (
        PHASE_APPROACH, PHASE_SETTLING, DockingSequencer)

    multi = MultiSourceFuser({SOURCE_TF: _fuser(min_frames=5)},
                             priors={SOURCE_TF: TF_PRIOR})
    seq = DockingSequencer(
        target_pose=[0.0, 0.0, 0.0], tol_xy=0.05, tol_yaw=0.05,
        controller=DockingController(), settling_min_frames=5,
        settling_time_s=0.30)
    for i in range(15):
        t = i * 0.05
        multi.add(SOURCE_TF, t, [-0.5, 0.0, 0.0])
        out = seq.step(t, multi.fuse(t))
    assert seq.phase == PHASE_APPROACH, f"仍停在 {seq.phase}: {out.detail}"
    assert seq.phase != PHASE_SETTLING


def test_only_relative_source():
    """只接相对源：输出就是相对源的融合值，来源标签为 relative。"""
    multi = MultiSourceFuser(
        {SOURCE_RELATIVE: _fuser()}, priors={SOURCE_RELATIVE: REL_PRIOR})
    _feed(multi, SOURCE_RELATIVE, 0.0, [[0.02, -0.03, 0.10]] * 5,
          var_xy=0.0004, var_yaw=0.0004)
    got = multi.fuse(0.20)
    assert got.valid
    assert got.source == SOURCE_RELATIVE
    assert abs(got.pose[0] - 0.02) < 1e-9
    assert abs(got.pose[1] + 0.03) < 1e-9
    assert abs(got.pose[2] - 0.10) < 1e-9


def test_conflict_weighted_toward_relative():
    """TF 在 (0,0)、相对源在 (0.1,0)：加权后 x = 0.1*4/(4+100) * 100 ... 见下。

    w_tf = 1/0.01 = 100，w_rel = 4/0.0004 = 10000，合计 10100，
    归一化 w_rel = 10000/10100 = 0.990099，故 x = 0.0990099。
    """
    multi = MultiSourceFuser(
        {SOURCE_TF: _fuser(), SOURCE_RELATIVE: _fuser()},
        priors={SOURCE_TF: TF_PRIOR, SOURCE_RELATIVE: REL_PRIOR},
        priority_gain=4.0)
    _feed(multi, SOURCE_TF, 0.0, [[0.0, 0.0, 0.0]] * 5)
    _feed(multi, SOURCE_RELATIVE, 0.0, [[0.1, 0.0, 0.0]] * 5)
    got = multi.fuse(0.20)

    assert got.valid
    assert got.source == "fused"
    assert got.n_sources == 2
    assert abs(got.weights[SOURCE_RELATIVE] - 10000.0 / 10100.0) < 1e-9
    assert abs(got.weights[SOURCE_TF] - 100.0 / 10100.0) < 1e-9
    assert abs(got.pose[0] - 0.09900990099) < 1e-8
    assert abs(got.pose[1]) < 1e-9
    assert abs(got.pose[2]) < 1e-9
    # 位置误差从 0.10 m 收敛到 < 0.002 m，体现"相对源有效时优先"
    assert abs(got.pose[0] - 0.1) < 0.002


def test_conflict_gain_one_is_midpoint():
    """priority_gain=1 且两源方差相同时，位置取中点 0.05。"""
    multi = MultiSourceFuser(
        {SOURCE_TF: _fuser(), SOURCE_RELATIVE: _fuser()},
        priors={SOURCE_TF: (0.0004, 0.0004), SOURCE_RELATIVE: REL_PRIOR},
        priority_gain=1.0)
    _feed(multi, SOURCE_TF, 0.0, [[0.0, 0.0, 0.0]] * 5)
    _feed(multi, SOURCE_RELATIVE, 0.0, [[0.1, 0.0, 0.0]] * 5)
    got = multi.fuse(0.20)
    assert abs(got.pose[0] - 0.05) < 1e-9


def test_relative_lost_falls_back_to_tf():
    """相对源在 t=0.5 后断流：t=1.0 时过期（stale 0.3s），回退到 TF。"""
    multi = MultiSourceFuser(
        {SOURCE_TF: _fuser(), SOURCE_RELATIVE: _fuser(stale_s=0.3)},
        priors={SOURCE_TF: TF_PRIOR, SOURCE_RELATIVE: REL_PRIOR},
        priority_gain=4.0)
    _feed(multi, SOURCE_RELATIVE, 0.0, [[0.1, 0.0, 0.0]] * 11)  # 0.0–0.5 s
    for i in range(21):                                          # 0.0–1.0 s
        multi.add(SOURCE_TF, i * 0.05, [0.0, 0.0, 0.0])

    early = multi.fuse(0.45)
    assert early.valid and early.source == "fused"

    late = multi.fuse(1.00)
    assert late.valid
    assert late.source == SOURCE_TF
    assert late.components[SOURCE_RELATIVE].valid is False
    assert abs(late.pose[0]) < 1e-9


def test_no_source_valid_reports_reason():
    multi = MultiSourceFuser({SOURCE_TF: _fuser()}, priors={SOURCE_TF: TF_PRIOR})
    got = multi.fuse(1.0)
    assert not got.valid
    assert got.pose is None
    assert "无可用来源" in got.reason


def test_unknown_source_raises():
    multi = MultiSourceFuser({SOURCE_TF: _fuser()})
    with pytest.raises(KeyError):
        multi.add("camera", 0.0, [0.0, 0.0, 0.0])


def test_station_pose_to_frame_numbers():
    """站位系原点 (1, 2, pi/2)：站位系 (0.5, 0) -> 目标系 (1.0, 2.5, pi/2)。"""
    out = station_pose_to_frame([0.5, 0.0, 0.0], [1.0, 2.0, math.pi / 2])
    assert abs(out[0] - 1.0) < 1e-9
    assert abs(out[1] - 2.5) < 1e-9
    assert abs(out[2] - math.pi / 2) < 1e-9


def test_station_frame_round_trip():
    origin = [3.2, -1.4, 0.7]
    pose = [0.12, -0.05, -0.3]
    forward = station_pose_to_frame(pose, origin)
    back = frame_pose_to_station(forward, origin)
    assert np.allclose(back, pose, atol=1e-12)


def test_variance_from_covariance_zero_uses_default():
    var_xy, var_yaw = variance_from_covariance([0.0] * 36, 0.0004, 0.0009)
    assert var_xy == 0.0004
    assert var_yaw == 0.0009


def test_variance_from_covariance_reads_diagonal():
    cov = [0.0] * 36
    cov[0] = 0.04     # x
    cov[7] = 0.02     # y
    cov[35] = 0.01    # yaw
    var_xy, var_yaw = variance_from_covariance(cov, 1.0, 1.0)
    assert abs(var_xy - 0.03) < 1e-12
    assert abs(var_yaw - 0.01) < 1e-12


def test_variance_from_covariance_bad_input_uses_default():
    assert variance_from_covariance([0.1] * 5, 0.0004, 0.0009) == (0.0004, 0.0009)
    bad = [float("nan")] * 36
    assert variance_from_covariance(bad, 0.0004, 0.0009) == (0.0004, 0.0009)

def test_fused_dispersion_never_exceeds_best_source():
    """M2-1 case_1 回归：融合离散度按 1/sum(1/var) 合成，恒不超过最优来源。

    旧实现用"各来源方差加权平均"，会把 TF 的高方差摊到结果上：两个来源都
    不可信时 sqrt 后刚好越过 0.15 m 门槛，状态机便误判"位姿估计丢失"。
    大角度原位旋转（相对源窗口内离散度变大）正是触发该误判的形态。
    """
    multi = MultiSourceFuser(
        {SOURCE_TF: _fuser(), SOURCE_RELATIVE: _fuser()},
        priors={SOURCE_TF: (0.04, 0.01), SOURCE_RELATIVE: (0.02, 0.02)},
        priority_gain=10.0)
    for i in range(6):
        t = i * 0.05
        multi.add(SOURCE_TF, t, [0.0, 0.0, 0.0])
        multi.add(SOURCE_RELATIVE, t, [0.0, 0.0, 0.0], var_xy=0.02, var_yaw=0.02)
    got = multi.fuse(0.30)
    assert got.valid and got.n_sources == 2
    assert got.pos_dispersion <= math.sqrt(0.02) + 1e-9, got.pos_dispersion
    assert got.yaw_dispersion <= math.sqrt(0.02) + 1e-9, got.yaw_dispersion
