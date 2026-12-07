"""确定性闭环仿真：控制器 + 融合 + 状态机 → 运动学被控对象。

被控对象包含可配置指令延迟；估计器加入了可配置高斯噪声（固定种子）。
覆盖：初始偏差网格、AMCL 量级噪声、估计丢失、噪声过大、取消、极限环。
"""
import math
import os
import random
import sys
from collections import deque

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from ranger_mini_v3_docking.controller import DockingController  # noqa: E402
from ranger_mini_v3_docking.pose_fusion import PoseFuser  # noqa: E402
from ranger_mini_v3_docking.se2 import wrap_angle  # noqa: E402
from ranger_mini_v3_docking import sequencer as sq  # noqa: E402

DT = 0.05
TOL_XY = 0.10       # m，测试站位容差
TOL_YAW = 0.10      # rad，约 5.7°
TARGET = np.array([2.0, 1.0, 0.5])


class Plant:
    """独角车 / 全向底盘；``delay_steps`` 模拟指令传输延迟。"""

    def __init__(self, pose, kind="diff", delay_steps=2):
        self.pose = np.array(pose, dtype=float)
        self.kind = kind
        self._queue = deque([(0.0, 0.0, 0.0)] * delay_steps)

    def step(self, cmd, dt):
        if self._queue is not None and len(self._queue) > 0:
            self._queue.append(tuple(cmd))
            c = self._queue.popleft()
        else:
            c = cmd
        vx, vy, wz = float(c[0]), float(c[1]), float(c[2])
        x, y, yaw = self.pose
        if self.kind == "diff":
            # cmd_vel_to_joints.py 只读 linear.x / angular.z，vy 被忽略
            vy = 0.0
            if abs(wz) > 1e-9:
                r = vx / wz
                x += r * (math.sin(yaw + wz * dt) - math.sin(yaw))
                y += r * (-math.cos(yaw + wz * dt) + math.cos(yaw))
            else:
                x += vx * math.cos(yaw) * dt
                y += vx * math.sin(yaw) * dt
        else:
            c_, s_ = math.cos(yaw), math.sin(yaw)
            x += (c_ * vx - s_ * vy) * dt
            y += (s_ * vx + c_ * vy) * dt
        self.pose = np.array([x, y, wrap_angle(yaw + wz * dt)])


def _sign_flips(values, threshold):
    signs = []
    for v in values:
        if abs(v) > threshold:
            signs.append(1 if v > 0 else -1)
    return sum(1 for a, b in zip(signs, signs[1:]) if a != b)


def run_docking(init_pose, kind="diff", sigma_xy=0.0, sigma_yaw=0.0,
                seed=0, lateral=False, delay_steps=2, max_time=30.0,
                lose_at=None, cancel_at=None, ctrl_kwargs=None,
                seq_kwargs=None, fusion_window_s=0.50, fusion_min_frames=8,
                **extra_seq_kwargs):
    """跑一次闭环，返回统计字典。"""
    rng = random.Random(seed)
    plant = Plant(init_pose, kind=kind, delay_steps=delay_steps)
    ctrl_args = dict(lateral_enabled=lateral)
    ctrl_args.update(ctrl_kwargs or {})
    ctrl = DockingController(**ctrl_args)
    fuser = PoseFuser(window_s=fusion_window_s,
                      min_frames=fusion_min_frames,
                      stale_s=0.25, mad_k=3.0, min_gate_m=0.30)
    seq_args = dict(
        coarse_radius=0.30, fine_margin=0.40,
        settling_min_frames=8, settling_time_s=0.50,
        hold_time_s=2.00, total_timeout_s=max_time,
        lost_timeout_s=1.00, fine_timeout_s=40.0,
        stagnation_window_s=8.0, stagnation_progress_m=0.01,
        stagnation_min_distance_m=0.05, max_verify_retries=5,
        verify_grace_s=0.30, release_margin_m=0.05,
        nominal_dt=DT)
    seq_args.update(seq_kwargs or {})
    seq_args.update(extra_seq_kwargs)
    seq = sq.DockingSequencer(TARGET, TOL_XY, TOL_YAW, ctrl, **seq_args)

    now = 0.0
    out = None
    vx_cmds = []
    wz_cmds = []
    cmds = []
    while now < max_time:
        if lose_at is not None and now >= lose_at:
            est = None
        else:
            meas = np.array([
                plant.pose[0] + (rng.gauss(0.0, sigma_xy) if sigma_xy else 0.0),
                plant.pose[1] + (rng.gauss(0.0, sigma_xy) if sigma_xy else 0.0),
                plant.pose[2] + (rng.gauss(0.0, sigma_yaw) if sigma_yaw else 0.0),
            ])
            if sigma_yaw:
                meas[2] = wrap_angle(meas[2])
            fuser.add(now, meas)
            est = fuser.fuse(now)

        if cancel_at is not None and now >= cancel_at and not seq.done:
            seq.cancel(now)

        out = seq.step(now, est)
        cmd = out.cmd
        cmds.append(cmd)
        vx_cmds.append(cmd[0])
        wz_cmds.append(cmd[2])
        plant.step(cmd, DT)
        now += DT
        if out.done:
            break

    return {
        "success": bool(out.success),
        "failure": int(out.failure_reason),
        "time": now,
        "err_pos": float(math.hypot(plant.pose[0] - TARGET[0],
                                    plant.pose[1] - TARGET[1])),
        "err_yaw": float(abs(wrap_angle(plant.pose[2] - TARGET[2]))),
        "vx_flips": _sign_flips(vx_cmds, 1e-6),
        "wz_flips": _sign_flips(wz_cmds, 0.01),
        "min_vx": float(min(vx_cmds)),
        "cmds": cmds,
        "phase": int(out.phase),
    }


def _grid(rxy=0.15, ryaw=math.radians(15.0)):
    for dx in (-rxy, 0.0, rxy):
        for dy in (-rxy, 0.0, rxy):
            for dyaw in (-ryaw, 0.0, ryaw):
                yield dx, dy, dyaw


def test_noise_free_grid_converges_all_cases():
    results = []
    for dx, dy, dyaw in _grid():
        init = [TARGET[0] + dx, TARGET[1] + dy, TARGET[2] + dyaw]
        r = run_docking(init, kind="diff", delay_steps=2)
        results.append((dx, dy, dyaw, r))
        assert r["success"], f"未收敛: d=({dx},{dy},{dyaw}) r={r}"
        assert r["err_pos"] <= TOL_XY, r
        assert r["err_yaw"] <= TOL_YAW, r
    times = [r["time"] for _, _, _, r in results]
    errs = [r["err_pos"] for _, _, _, r in results]
    assert max(times) < 25.0, max(times)
    assert max(errs) < 0.05, max(errs)
    # 无极限环：前后方向最多切换一次（倒车→前进）；转向翻转少量
    assert all(r["vx_flips"] <= 1 for _, _, _, r in results)
    assert all(r["wz_flips"] <= 5 for _, _, _, r in results), \
        [r["wz_flips"] for _, _, _, r in results]
    print(f"[grid] n={len(results)} max_t={max(times):.2f}s "
          f"max_err={max(errs):.4f}m mean_t={np.mean(times):.2f}s")


def test_omnidirectional_grid_converges():
    results = []
    for dx, dy, dyaw in _grid():
        init = [TARGET[0] + dx, TARGET[1] + dy, TARGET[2] + dyaw]
        r = run_docking(init, kind="omni", lateral=True, delay_steps=2)
        results.append(r)
        assert r["success"], f"未收敛: d=({dx},{dy},{dyaw}) r={r}"
        assert r["err_pos"] <= TOL_XY
        assert r["err_yaw"] <= TOL_YAW
    assert max(r["time"] for r in results) < 10.0
    assert max(r["err_pos"] for r in results) < 0.05


def test_amcl_level_noise_behavior():
    """σ=0.08 m / 0.03 rad（AMCL RMS 量级）下的成功率与终点误差。"""
    results = []
    for i, (dx, dy, dyaw) in enumerate(_grid(0.10, math.radians(10.0))):
        init = [TARGET[0] + dx, TARGET[1] + dy, TARGET[2] + dyaw]
        r = run_docking(init, sigma_xy=0.08, sigma_yaw=0.03, seed=100 + i,
                        delay_steps=2, max_time=40.0)
        results.append(r)
    n = len(results)
    successes = [r for r in results if r["success"]]
    rate = len(successes) / n
    errs = [r["err_pos"] for r in successes]
    times = [r["time"] for r in successes]
    print(f"[noise 0.08] SR={len(successes)}/{n} max_err={max(errs):.3f}m "
          f"mean_err={np.mean(errs):.3f}m max_t={max(times):.1f}s")
    # 慢速+多帧融合应能稳定成功；若实测达不到，按任务要求如实记录
    assert rate >= 0.9, f"成功率 {rate:.2f} 低于 0.9: {results}"
    assert max(times) < 30.0, max(times)
    for r in successes:
        assert r["err_pos"] <= TOL_XY + 1e-9, r
        assert r["err_yaw"] <= TOL_YAW + 1e-9, r
    # 不得出现前后方向反复切换（极限环）
    assert all(r["vx_flips"] <= 1 for r in results)


def test_large_noise_never_reports_success():
    """σ=0.5 m 的粗估计下不得误报 success。"""
    results = []
    for i, (dx, dy, dyaw) in enumerate(_grid(0.10, math.radians(10.0))):
        init = [TARGET[0] + dx, TARGET[1] + dy, TARGET[2] + dyaw]
        r = run_docking(init, sigma_xy=0.5, sigma_yaw=0.3, seed=500 + i,
                        delay_steps=2, max_time=40.0)
        results.append(r)
    assert not any(r["success"] for r in results), results
    allowed = {sq.FAIL_OUT_OF_TOLERANCE, sq.FAIL_TIMEOUT, sq.FAIL_TARGET_LOST}
    assert all(r["failure"] in allowed for r in results), \
        [(r["failure"], r["err_pos"]) for r in results]
    print("[noise 0.5] failures=", [r["failure"] for r in results])


def test_estimate_loss_fails_target_lost_with_zero_cmd():
    init = [TARGET[0] + 0.15, TARGET[1] - 0.1, TARGET[2] + 0.1]
    r = run_docking(init, delay_steps=2, lose_at=1.0, max_time=15.0)
    assert r["failure"] == sq.FAIL_TARGET_LOST
    assert not r["success"]
    # lose_at 之后状态机立即输出零速度（延迟由被控对象负责）
    lost_idx = int(round(1.0 / DT))
    assert all(c == (0.0, 0.0, 0.0) for c in r["cmds"][lost_idx:])


def test_cancel_gives_aborted_and_zero_cmd():
    init = [TARGET[0] + 0.2, TARGET[1] + 0.1, TARGET[2] - 0.1]
    r = run_docking(init, delay_steps=2, cancel_at=1.0, max_time=15.0)
    assert r["failure"] == sq.FAIL_ABORTED
    assert not r["success"]
    idx = int(round(1.0 / DT))
    assert all(c == (0.0, 0.0, 0.0) for c in r["cmds"][idx:])


def test_command_delay_still_converges():
    init = [TARGET[0] - 0.15, TARGET[1] + 0.15, TARGET[2] + 0.2]
    for delay in (0, 1, 4):
        r = run_docking(init, delay_steps=delay, max_time=20.0)
        assert r["success"], (delay, r)
        assert r["err_pos"] <= TOL_XY
