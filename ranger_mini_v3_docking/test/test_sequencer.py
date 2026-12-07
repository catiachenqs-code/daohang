"""状态机单测：阶段推进、失败原因、零速度、取消。"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking.controller import DockingController  # noqa: E402
from ranger_mini_v3_docking.pose_fusion import FusedEstimate  # noqa: E402
from ranger_mini_v3_docking import sequencer as sq  # noqa: E402

DT = 0.05
TARGET = [1.0, 2.0, 0.3]


def _est(pose, n=5):
    p = np.asarray(pose, dtype=float)
    return FusedEstimate(pose=p, valid=True, n_frames=n, n_raw=n,
                         pos_dispersion=0.0, yaw_dispersion=0.0, age=0.0)


def _make(tol_xy=0.10, tol_yaw=0.10, **kw):
    ctrl = DockingController()
    defaults = dict(
        coarse_radius=0.30,
        fine_margin=0.50,
        settling_min_frames=3,
        settling_time_s=0.20,
        hold_time_s=0.50,
        total_timeout_s=20.0,
        lost_timeout_s=0.30,
        fine_timeout_s=2.0,
        stagnation_window_s=0.50,
        stagnation_progress_m=0.01,
        stagnation_min_distance_m=0.05,
        max_verify_retries=5,
        verify_grace_s=0.0,
        nominal_dt=DT,
    )
    defaults.update(kw)
    return sq.DockingSequencer(TARGET, tol_xy, tol_yaw, ctrl, **defaults)


def test_success_phase_order():
    seq = _make()
    phases = []
    t = 0.0
    out = None
    for _ in range(100):
        out = seq.step(t, _est(TARGET))
        phases.append(out.phase)
        if out.done:
            break
        t += DT
    assert out.done and out.success
    assert out.failure_reason == sq.FAIL_NONE
    assert out.cmd == (0.0, 0.0, 0.0)
    assert phases[0] == sq.PHASE_SETTLING
    assert sq.PHASE_APPROACH in phases
    assert sq.PHASE_FINE_ALIGN in phases
    assert sq.PHASE_VERIFY in phases
    assert phases[-1] == sq.PHASE_DONE
    # 停稳 0.2 + 保持 0.5，约 0.8 s
    assert 0.7 < out.elapsed_s < 1.0


def test_settling_waits_for_frames():
    seq = _make(settling_min_frames=5, settling_time_s=0.5)
    t = 0.0
    for _ in range(9):  # 0.45 s
        out = seq.step(t, _est(TARGET, n=4))
        assert out.phase == sq.PHASE_SETTLING
        t += DT
    # 帧数够了还要再等停稳时间
    for _ in range(14):  # 0.7 s
        out = seq.step(t, _est(TARGET, n=5))
        t += DT
    assert out.phase in (sq.PHASE_APPROACH, sq.PHASE_FINE_ALIGN,
                         sq.PHASE_VERIFY, sq.PHASE_DONE)


def test_target_lost_fails_with_zero_cmd():
    seq = _make()
    t = 0.0
    for _ in range(5):
        seq.step(t, _est([1.0, 1.9, 0.3]))
        t += DT
    out = None
    for _ in range(20):  # 1.0 s > lost_timeout 0.3
        out = seq.step(t, None)
        assert out.cmd == (0.0, 0.0, 0.0)
        t += DT
        if out.done:
            break
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_TARGET_LOST


def _multi_est(pose, comp_pos=0.03, comp_yaw=0.02, disp_pos=0.30,
               yaw_disp=0.09, comp_key="odom_locked"):
    """构造一个"融合离散度越限、但锁定来源本身仍可信"的多来源估计。"""
    from ranger_mini_v3_docking.pose_source import MultiEstimate

    comp = FusedEstimate(pose=np.asarray(pose, dtype=float), valid=True,
                         n_frames=8, n_raw=10, pos_dispersion=comp_pos,
                         yaw_dispersion=comp_yaw, age=0.0)
    return MultiEstimate(
        pose=np.asarray(pose, dtype=float), valid=True, source="fused",
        pos_dispersion=disp_pos, yaw_dispersion=yaw_disp, age=0.0,
        n_frames=8, n_raw=10, components={comp_key: comp})


def test_locked_rotation_holds_instead_of_target_lost():
    """M2-1 case_1 回归：大角度原位旋转的短时离散度越限不得判 TARGET_LOST。

    融合结果被离散度门限否掉、但 odom_locked 来源仍有效且其自身离散度在
    max_fusion_*_dispersion 内 → 停车保持，不计入 lost 计时。
    """
    seq = _make(lost_timeout_s=0.30)
    t = 0.0
    outs = []
    for _ in range(80):  # 4 s，远超 lost_timeout
        out = seq.step(t, _multi_est([1.0, 2.2, 0.3]))
        outs.append(out)
        t += DT
        assert out.cmd == (0.0, 0.0, 0.0)
        assert not out.done, f"锁定期间被误判失败: {out.failure_reason} {out.detail}"
    assert "保持等待" in outs[-1].detail


def test_unlocked_or_over_limit_still_fails_target_lost():
    """真丢失保护不能放松：锁定来源方差越限时仍按 TARGET_LOST 失败。"""
    seq = _make(lost_timeout_s=0.30)
    t = 0.0
    out = None
    for _ in range(40):
        out = seq.step(t, _multi_est([1.0, 2.2, 0.3], comp_pos=0.30))
        t += DT
        if out.done:
            break
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_TARGET_LOST

    # 没有锁定来源（纯 TF 高离散度）同样必须失败
    seq2 = _make(lost_timeout_s=0.30)
    t = 0.0
    for _ in range(40):
        out = seq2.step(t, _multi_est([1.0, 2.2, 0.3], comp_key="tf"))
        t += DT
        if out.done:
            break
    assert out.done and out.failure_reason == sq.FAIL_TARGET_LOST


def test_high_dispersion_rejected_as_target_lost():
    seq = _make()
    est = FusedEstimate(pose=np.asarray(TARGET, dtype=float), valid=True,
                        n_frames=8, n_raw=10, pos_dispersion=0.40,
                        yaw_dispersion=0.02, age=0.0)
    t = 0.0
    out = None
    for _ in range(30):
        out = seq.step(t, est)
        assert out.phase != sq.PHASE_VERIFY
        assert not out.success
        t += DT
        if out.done:
            break
    assert out.done
    assert out.failure_reason == sq.FAIL_TARGET_LOST


def test_out_of_tolerance_after_fine_timeout():
    seq = _make(fine_timeout_s=0.5)
    pose = [TARGET[0] + 0.15, TARGET[1], TARGET[2]]
    t = 0.0
    out = None
    for _ in range(200):
        out = seq.step(t, _est(pose))
        t += DT
        if out.done:
            break
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_OUT_OF_TOLERANCE
    assert out.cmd == (0.0, 0.0, 0.0)
    assert "精对准超时" in out.detail


def test_stagnation_in_approach():
    seq = _make(stagnation_window_s=0.4)
    pose = [TARGET[0] + 1.0, TARGET[1], TARGET[2]]
    t = 0.0
    out = None
    for _ in range(200):
        out = seq.step(t, _est(pose))
        t += DT
        if out.done:
            break
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_TIMEOUT
    assert "停滞" in out.detail


def test_total_timeout():
    seq = _make(total_timeout_s=0.30)
    t = 0.0
    out = None
    for _ in range(20):
        out = seq.step(t, _est(TARGET))
        t += DT
        if out.done:
            break
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_TIMEOUT
    assert "总超时" in out.detail


def test_cancel_yields_aborted_and_zero():
    seq = _make()
    seq.step(0.0, _est(TARGET))
    seq.cancel(0.05)
    out = seq.step(0.10, _est(TARGET))
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_ABORTED
    assert out.cmd == (0.0, 0.0, 0.0)
    # 取消后继续 step 仍为零速
    out2 = seq.step(0.20, _est(TARGET))
    assert out2.cmd == (0.0, 0.0, 0.0)


def test_verify_retry_limit():
    seq = _make(max_verify_retries=2, hold_time_s=1.0, fine_timeout_s=5.0)
    t = 0.0
    # 进入 VERIFY
    for _ in range(40):
        out = seq.step(t, _est(TARGET))
        t += DT
        if out.phase == sq.PHASE_VERIFY:
            break
    assert out.phase == sq.PHASE_VERIFY
    # 反复越界：每次回精对准再进入校验
    for k in range(4):
        out = seq.step(t, _est([TARGET[0] + 0.2, TARGET[1], TARGET[2]]))
        t += DT
        out = seq.step(t, _est(TARGET))
        t += DT
        if out.done:
            break
    assert out.done and not out.success
    assert out.failure_reason == sq.FAIL_OUT_OF_TOLERANCE
    assert "越界" in out.detail


def test_deterministic_and_yaw_error_absolute():
    seq1, seq2 = _make(), _make()
    pose = [TARGET[0] + 0.1, TARGET[1] - 0.1, TARGET[2] - 0.2]
    t = 0.0
    for _ in range(50):
        o1 = seq1.step(t, _est(pose))
        o2 = seq2.step(t, _est(pose))
        assert o1.cmd == o2.cmd
        assert o1.phase == o2.phase
        assert o1.err_yaw >= 0.0
        assert o1.err_pos >= 0.0
        t += DT
