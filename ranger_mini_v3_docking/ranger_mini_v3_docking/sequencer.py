"""对接阶段状态机（纯 Python，不依赖 ROS，也不自己读时钟）。

阶段与 ``DockToStation.Feedback.PHASE_*`` 数值一致：

    SETTLING(2) → APPROACH(3) → FINE_ALIGN(4) → VERIFY(5) → DONE(6)

``PHASE_STAGING`` 由 ROS 节点在进入本状态机前完成。失败原因与
``DockingResult.FAIL_*`` 数值一致。时间全部由调用方通过 ``step(now, ...)``
传入，便于用确定性仿真做闭环测试。
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np

from .controller import DockingController
from .pose_fusion import FusedEstimate
from .se2 import angle_diff

# 与 ranger_mini_v3_interfaces/action/DockToStation.action 对齐
PHASE_IDLE = 0
PHASE_STAGING = 1
PHASE_SETTLING = 2
PHASE_APPROACH = 3
PHASE_FINE_ALIGN = 4
PHASE_VERIFY = 5
PHASE_DONE = 6

# 与 ranger_mini_v3_interfaces/msg/DockingResult.msg 对齐
FAIL_NONE = 0
FAIL_TIMEOUT = 1
FAIL_TARGET_LOST = 2
FAIL_OUT_OF_TOLERANCE = 3
FAIL_COLLISION = 4
FAIL_ABORTED = 5
FAIL_STAGING = 6
FAIL_INVALID_GOAL = 7


@dataclass
class SequencerOutput:
    """一帧状态机输出；失败/完成后 ``cmd`` 恒为零。"""
    cmd: Tuple[float, float, float]
    phase: int
    err_pos: float
    err_yaw: float
    done: bool
    success: bool
    failure_reason: int
    detail: str
    elapsed_s: float


class DockingSequencer:
    """把“当前估计”推进为阶段、速度指令与最终判定。"""

    def __init__(
            self,
            target_pose,
            tol_xy,
            tol_yaw,
            controller: DockingController,
            coarse_radius=0.30,          # m，粗接近转入精对准
            fine_margin=0.85,            # 精对准收敛到容差的该倍数内
            settling_min_frames=5,
            settling_time_s=0.50,
            hold_time_s=2.00,
            total_timeout_s=120.0,
            lost_timeout_s=1.00,
            fine_timeout_s=30.0,
            stagnation_window_s=8.0,
            stagnation_progress_m=0.01,
            stagnation_min_distance_m=0.05,
            max_verify_retries=5,
            verify_grace_s=0.30,
            release_margin_m=0.05,
            max_fusion_dispersion_m=0.15,
            max_fusion_yaw_dispersion=0.08,
            nominal_dt=0.05,
    ):
        self.target = np.asarray(target_pose, dtype=float).reshape(3).copy()
        self.tol_xy = float(tol_xy)
        self.tol_yaw = float(tol_yaw)
        if self.tol_xy <= 0.0 or self.tol_yaw <= 0.0:
            raise ValueError("容差必须为正")
        if not 0.0 < fine_margin <= 1.0:
            raise ValueError("fine_margin 应在 (0, 1]")
        self.controller = controller

        self.coarse_radius = float(coarse_radius)
        self.fine_margin = float(fine_margin)
        self.settling_min_frames = int(settling_min_frames)
        self.settling_time_s = float(settling_time_s)
        self.hold_time_s = float(hold_time_s)
        self.total_timeout_s = float(total_timeout_s)
        self.lost_timeout_s = float(lost_timeout_s)
        self.fine_timeout_s = float(fine_timeout_s)
        self.stagnation_window_s = float(stagnation_window_s)
        self.stagnation_progress_m = float(stagnation_progress_m)
        self.stagnation_min_distance_m = float(stagnation_min_distance_m)
        self.max_verify_retries = int(max_verify_retries)
        self.verify_grace_s = float(verify_grace_s)
        self.release_margin_m = float(release_margin_m)
        self.max_fusion_dispersion_m = float(max_fusion_dispersion_m)
        self.max_fusion_yaw_dispersion = float(max_fusion_yaw_dispersion)
        self.nominal_dt = float(nominal_dt)

        self.phase = PHASE_SETTLING
        self.done = False
        self.success = False
        self.failure_reason = FAIL_NONE

        self._t0 = None
        self._last_now = None
        self._settle_start = None
        self._settle_frames = 0
        self._lost_since = None
        self._fine_start = None
        self._verify_start = None
        self._verify_out_since = None
        self._verify_retries = 0
        self._best_dist = float("inf")
        self._stagnation_time = None
        self._last_err_pos = 0.0
        self._last_err_yaw = 0.0
        self._detail = "等待停稳"

    @property
    def detail(self):
        """最近一次阶段说明（人读），供节点填 DockingResult.detail。"""
        return self._detail

    # ------------------------------------------------------------------ 公共接口
    def step(self, now, estimate: Optional[FusedEstimate],
             arm_stowed: bool = True) -> SequencerOutput:
        """推进一帧。``estimate`` 为 None 或 ``valid=False`` 视为估计丢失；
        ``arm_stowed=False`` 时强制零速等待并冻结计时，避免联锁期间误超时。
        """
        now = float(now)
        if self._t0 is None:
            self._t0 = now
        if self._last_now is None:
            dt = self.nominal_dt
        else:
            dt = max(0.0, now - self._last_now)
        self._last_now = now

        if not arm_stowed:
            self._t0 += dt
            if self._settle_start is not None:
                self._settle_start += dt
            if self._fine_start is not None:
                self._fine_start += dt
            if self._verify_start is not None:
                self._verify_start += dt
            if self._verify_out_since is not None:
                self._verify_out_since += dt
            if self._stagnation_time is not None:
                self._stagnation_time += dt
            if self._lost_since is not None:
                self._lost_since += dt
            self.controller.reset()
            self._detail = "机械臂未收起，零速等待"
            return self._output((0.0, 0.0, 0.0), now - self._t0)

        elapsed = now - self._t0

        if self.done:
            return self._output((0.0, 0.0, 0.0), elapsed)

        # 总超时优先判定
        if elapsed > self.total_timeout_s:
            return self._fail(FAIL_TIMEOUT, f"总超时 {elapsed:.1f}s", elapsed)

        pose = None
        valid = False
        n_frames = 0
        if estimate is not None:
            if hasattr(estimate, "valid"):
                valid = bool(estimate.valid) and estimate.pose is not None
                pose = estimate.pose
                n_frames = int(getattr(estimate, "n_frames", 0))
                # 离散度过大说明估计源本身不可信（例如 AMCL 完全跟丢）。
                # 此时宁可判 TARGET_LOST，也不能拿它去“成功”校验。
                if valid:
                    if (float(getattr(estimate, "pos_dispersion", 0.0))
                            > self.max_fusion_dispersion_m
                            or float(getattr(estimate, "yaw_dispersion", 0.0))
                            > self.max_fusion_yaw_dispersion):
                        valid = False
            else:
                pose = np.asarray(estimate, dtype=float).reshape(3)
                valid = bool(np.all(np.isfinite(pose)))
                n_frames = 1

        if not valid:
            if self._locked_hold(estimate):
                # 大角度原位旋转时前视相机短时看不到目标，相对源在窗口内的
                # 离散度会临时变大。只要"已锁定且方差未超限"，这属于传感瞬态
                # 而不是真丢目标：停车保持、不计入 lost 计时（总超时仍在管总
                # 时长），恢复后原地继续。未锁定 / 方差越限仍走下面的真丢失分支。
                self._lost_since = None
                self._detail = "估计暂不可信（已锁定，保持等待）"
                return self._output((0.0, 0.0, 0.0), elapsed)
            # 估计丢失：停车等待，超过 lost_timeout 判失败。
            if self._lost_since is None:
                self._lost_since = now
                self._settle_start = None
                self._settle_frames = 0
                self.controller.reset()
            if now - self._lost_since > self.lost_timeout_s:
                return self._fail(
                    FAIL_TARGET_LOST,
                    f"位姿估计丢失 {now - self._lost_since:.2f}s", elapsed)
            self._detail = "位姿估计丢失，停车等待"
            return self._output((0.0, 0.0, 0.0), elapsed)

        # 估计恢复
        if self._lost_since is not None:
            self._lost_since = None
            self.controller.reset()
        self._last_err_pos, self._last_err_yaw = self._errors(pose)

        if self.phase == PHASE_SETTLING:
            return self._step_settling(now, pose, n_frames, elapsed)
        if self.phase == PHASE_APPROACH:
            return self._step_approach(now, pose, dt, elapsed)
        if self.phase == PHASE_FINE_ALIGN:
            return self._step_fine(now, pose, dt, elapsed)
        if self.phase == PHASE_VERIFY:
            return self._step_verify(now, pose, elapsed)
        # PHASE_DONE / 其他：保持零速
        return self._output((0.0, 0.0, 0.0), elapsed)

    def cancel(self, now=None, detail="被外部取消"):
        """外部取消：立即进入失败终态，后续 step 均输出零速度。"""
        if self.done:
            return
        self._fail(FAIL_ABORTED, detail, self._elapsed(now))
        self.done = True
        self.success = False
        self.failure_reason = FAIL_ABORTED

    # ------------------------------------------------------------------ 阶段实现
    def _step_settling(self, now, pose, n_frames, elapsed):
        self.controller.reset()
        if n_frames < self.settling_min_frames:
            self._settle_start = None
            self._settle_frames = 0
            self._detail = f"收集估计 {n_frames}/{self.settling_min_frames}"
            return self._output((0.0, 0.0, 0.0), elapsed)
        if self._settle_start is None:
            self._settle_start = now
            self._settle_frames = 0
        self._settle_frames += 1
        held = now - self._settle_start
        if (self._settle_frames >= self.settling_min_frames
                and held >= self.settling_time_s):
            self.phase = PHASE_APPROACH
            self._reset_stagnation(now)
            self._detail = "停稳完成，开始粗接近"
        else:
            self._detail = f"停稳 {held:.2f}/{self.settling_time_s:.2f}s"
        return self._output((0.0, 0.0, 0.0), elapsed)

    def _step_approach(self, now, pose, dt, elapsed):
        err_pos, err_yaw = self._errors(pose)
        if err_pos <= self.coarse_radius:
            self.phase = PHASE_FINE_ALIGN
            self._fine_start = now
            self._reset_stagnation(now)
            self.controller.reset()
            self._detail = "进入精对准"
            return self._output((0.0, 0.0, 0.0), elapsed)

        if self._stagnated(now, err_pos):
            return self._fail(
                FAIL_TIMEOUT,
                f"粗接近停滞（距离 {err_pos:.3f} m 不再下降）", elapsed)

        cmd = self.controller.step(pose, self.target, dt, fine=False)
        self._detail = f"粗接近 {err_pos:.3f} m"
        return self._output(cmd, elapsed)

    def _step_fine(self, now, pose, dt, elapsed):
        err_pos, err_yaw = self._errors(pose)
        in_margin = (err_pos <= self.tol_xy * self.fine_margin
                     and err_yaw <= self.tol_yaw * self.fine_margin)
        if in_margin:
            self.phase = PHASE_VERIFY
            self._verify_start = now
            self._verify_out_since = None
            self._detail = "进入保持校验"
            return self._output((0.0, 0.0, 0.0), elapsed)

        if now - self._fine_start > self.fine_timeout_s:
            # 超时：若已达到真实容差仍给一次保持校验机会，否则判未进容差。
            if err_pos <= self.tol_xy and err_yaw <= self.tol_yaw:
                self.phase = PHASE_VERIFY
                self._verify_start = now
                self._verify_out_since = None
                self._detail = "精对准超时但已在容差内，进入校验"
                return self._output((0.0, 0.0, 0.0), elapsed)
            return self._fail(
                FAIL_OUT_OF_TOLERANCE,
                f"精对准超时，误差 {err_pos:.3f} m / {err_yaw:.3f} rad",
                elapsed)

        if self._stagnated(now, err_pos):
            return self._fail(
                FAIL_TIMEOUT,
                f"精对准停滞（距离 {err_pos:.3f} m 不再下降）", elapsed)

        # 传入容差导出的停止半径：非全向模式进入后只对朝向，
        # 防止在目标附近追逐带噪声的方位角（极限环）。
        cmd = self.controller.step(
            pose, self.target, dt, fine=True,
            stop_radius=self.tol_xy * self.fine_margin,
            release_radius=self.tol_xy + self.release_margin_m)
        self._detail = f"精对准 {err_pos:.3f} m / {err_yaw:.3f} rad"
        return self._output(cmd, elapsed)

    def _step_verify(self, now, pose, elapsed):
        err_pos, err_yaw = self._errors(pose)
        inside = err_pos <= self.tol_xy and err_yaw <= self.tol_yaw
        if not inside:
            # 估计噪声会让单帧偶然越界。只有持续越界超过 verify_grace_s
            # 才判定真实越界并退回精对准；短暂毛刺不打断保持计时。
            if self._verify_out_since is None:
                self._verify_out_since = now
            if now - self._verify_out_since >= self.verify_grace_s:
                self._verify_retries += 1
                if self._verify_retries > self.max_verify_retries:
                    return self._fail(
                        FAIL_OUT_OF_TOLERANCE,
                        f"保持校验期间反复越界（{self._verify_retries} 次）",
                        elapsed)
                self.phase = PHASE_FINE_ALIGN
                self._fine_start = now
                self._verify_out_since = None
                self.controller.reset()
                self._reset_stagnation(now)
                self._detail = "持续越界，回到精对准"
                return self._output((0.0, 0.0, 0.0), elapsed)
            self._detail = (
                f"保持校验（短暂越界 {now - self._verify_out_since:.2f}s）")
        else:
            self._verify_out_since = None

        held = now - self._verify_start
        if held >= self.hold_time_s:
            self.phase = PHASE_DONE
            self.done = True
            self.success = True
            self.failure_reason = FAIL_NONE
            self._detail = f"保持 {held:.2f}s 通过，对接成功"
            return self._output((0.0, 0.0, 0.0), elapsed)
        self._detail = f"保持校验 {held:.2f}/{self.hold_time_s:.2f}s"
        return self._output((0.0, 0.0, 0.0), elapsed)

    # ------------------------------------------------------------------ 内部工具
    def _locked_hold(self, estimate) -> bool:
        """估计被离散度门限否掉时，判断是否属于"已锁定且方差未超限"的瞬态。

        只看锁定类来源（``odom_locked`` / ``relative``）：任一有效且其自身离散度
        仍在 ``max_fusion_*_dispersion`` 以内，就说明目标仍在跟踪中，只是融合
        结果当下不可信，应当保持等待而不是判 ``FAIL_TARGET_LOST``。
        """
        components = getattr(estimate, "components", None)
        if not components:
            return False
        for name in ("odom_locked", "relative"):
            est = components.get(name)
            if est is None or not bool(getattr(est, "valid", False)):
                continue
            if getattr(est, "pose", None) is None:
                continue
            if (float(getattr(est, "pos_dispersion", float("inf")))
                    <= self.max_fusion_dispersion_m
                    and float(getattr(est, "yaw_dispersion", float("inf")))
                    <= self.max_fusion_yaw_dispersion):
                return True
        return False

    def _errors(self, pose):
        dx = self.target[0] - pose[0]
        dy = self.target[1] - pose[1]
        err_pos = float(math.hypot(dx, dy))
        err_yaw = float(abs(angle_diff(self.target[2], pose[2])))
        return err_pos, err_yaw

    def _reset_stagnation(self, now):
        self._best_dist = float("inf")
        self._stagnation_time = now

    def _stagnated(self, now, dist):
        """距离长时间没有实质下降 → 停滞。近目标（<min_distance）不判。"""
        # 原地转向阶段距离本就不会下降，不能算停滞（180° 转向在
        # 0.3 rad/s 上限下需要 10 s 量级，会误伤正常的转-走-转）。
        if self.controller.mode in ("diff_turn", "diff_final_rotate",
                                    "diff_align"):
            self._stagnation_time = now
            self._best_dist = min(self._best_dist, dist)
            return False
        if dist <= self.stagnation_min_distance_m:
            self._stagnation_time = now
            self._best_dist = min(self._best_dist, dist)
            return False
        if self._stagnation_time is None:
            self._stagnation_time = now
            self._best_dist = dist
            return False
        if self._best_dist - dist > self.stagnation_progress_m:
            self._best_dist = dist
            self._stagnation_time = now
            return False
        self._best_dist = min(self._best_dist, dist)
        return (now - self._stagnation_time) > self.stagnation_window_s

    def _fail(self, reason, detail, elapsed):
        self.phase = PHASE_DONE
        self.done = True
        self.success = False
        self.failure_reason = int(reason)
        self.controller.reset()
        self._detail = detail
        return self._output((0.0, 0.0, 0.0), elapsed)

    def _elapsed(self, now):
        if self._t0 is None:
            return 0.0
        if now is None:
            now = self._last_now if self._last_now is not None else self._t0
        return float(now) - self._t0

    def _output(self, cmd, elapsed):
        return SequencerOutput(
            cmd=(float(cmd[0]), float(cmd[1]), float(cmd[2])),
            phase=self.phase,
            err_pos=self._last_err_pos,
            err_yaw=self._last_err_yaw,
            done=self.done,
            success=self.success,
            failure_reason=self.failure_reason,
            detail=self._detail,
            elapsed_s=float(elapsed),
        )
