"""L2 里程计锁定目标跟踪器（纯 Python，不依赖 ROS）。

策略（技术路线 D3 / L2）：
1. 远处看清目标并连续确认 ``lock_confirm_frames`` 帧后，锁定 ``T_odom_target``；
2. 锁定后即使进入近处传感器盲区、拟合中断或偶发异常，仍持续用
   ``T_odom_target_locked`` 与当前里程计 ``T_odom_base`` 推算车相对目标位姿；
3. 盲区推算期间，协方差随自锁定/上次更新后的行驶距离与转角单调递增；
4. 若后续（例如 VERIFY 阶段）重新看到目标且通过门限，可平滑刷新锁定并重置漂移累积。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Tuple

from .fitting import FitResult
from .se2 import angle_diff, between_se2, wrap_angle


@dataclass(frozen=True)
class TrackerParams:
    """锁定与里程计推算不确定度参数（默认值均为假设值）。"""

    lock_confirm_frames: int = 2
    min_lock_confidence: float = 0.35
    # 锁定质量门（gate_N2）：连续 lock_confirm_frames 个**有效拟合帧**必须彼此一致
    # （位置互差 < lock_consistency_m、|Δyaw| < lock_consistency_yaw_rad）才允许锁定。
    # 103 帧真实回放（AIMemory/m2_runs/m2_1_diag_p1）：现状"连续 2 帧 ok 即锁"会把
    # 锁定点落在 partial 坏帧上（err 0.188 m）；加一致性门后锁定点落到完整好帧
    # （err 0.061 m），只晚 14 帧（≈2.3 s @6 Hz）。N=3 在同一段数据上饿死，不要用。
    lock_consistency_m: float = 0.05
    lock_consistency_yaw_rad: float = 0.10
    # 双保险：被锁帧必须是完整框（partial=False）。坏帧（err>0.2 m）全是短轴
    # 0.27~0.49 的 partial 残片。做成可配是为了 M2-2 的 1.60 m 宽矮台车——近距视野
    # 放不下整桌时需要关掉它。
    require_full_frame_for_lock: bool = True
    smooth_alpha: float = 0.35
    update_gate_m: float = 0.25             # 假设值：锁定后单帧跳变门限
    update_gate_yaw: float = 0.35           # 假设值
    # 锁定后漂移抑制（fix3 case_2 实锤）：门限内（< update_gate_m）但离锁定点超过
    # lock_hold_gate 的帧不再直接平滑进锁定——连续 6~9 帧偏 0.25 m 会把锁定点拖走
    # 0.23 m，相对位姿随之跳变、对接精对准反复重来直至超时。可疑帧先进缓冲，
    # 连续 drift_confirm_frames 帧彼此一致才视为真实漂移并重锁到中位数；
    # 中途出现门内帧即清空缓冲（瞬态漂移被整体丢弃，锁定点不动）。
    lock_hold_gate_m: float = 0.08
    lock_hold_gate_yaw_rad: float = 0.15
    drift_confirm_frames: int = 12
    odom_drift_xy_per_m: float = 0.02       # 假设值：每米里程计位置漂移标准差
    odom_drift_yaw_per_m: float = 0.02      # 假设值：每米里程计航向漂移标准差
    odom_drift_yaw_per_rad: float = 0.03    # 假设值：每弧度转向航向漂移标准差
    max_var_xy: float = 0.09                # 推算方差上限，避免数值无限大
    max_var_yaw: float = 0.09


@dataclass(frozen=True)
class RelativePoseEstimate:
    """输出的相对位姿估计（可直接转为 PoseWithCovarianceStamped）。"""

    valid: bool
    frame_id: str
    pose_in_frame: Tuple[float, float, float]
    target_in_odom: Tuple[float, float, float]
    var_xy: float
    var_yaw: float
    locked: bool
    blind_reckoning: bool
    traveled_since_fit_m: float
    turned_since_fit_rad: float
    confidence: float


class OdomTargetTracker:
    """将拟合得到的 ``T_odom_target`` 锁定到 ``odom`` 系，并持续推算相对位姿。"""

    def __init__(self, params: Optional[TrackerParams] = None):
        self.params = params or TrackerParams()
        self._odom_pose: Optional[Tuple[float, float, float]] = None
        self._prev_odom_pose: Optional[Tuple[float, float, float]] = None
        self._target_in_odom: Optional[Tuple[float, float, float]] = None
        self._locked_var_xy: float = 0.0004
        self._locked_var_yaw: float = 0.0004
        self._confidence: float = 0.0
        self._confirm_count: int = 0
        self._locked: bool = False
        self._traveled_m: float = 0.0
        self._turned_rad: float = 0.0
        self._last_fit_stamp: Optional[float] = None
        self._last_odom_stamp: Optional[float] = None
        self._lock_window = []          # 最近有效帧 (x, y, yaw, partial, span_x, span_y)
        self._lock_frame_info = None    # 锁定瞬间被锁帧的 span/partial，供日志
        self._drift_buf = []            # 锁定后超出紧门限的可疑帧（连续）

    @property
    def locked(self) -> bool:
        return self._locked

    @property
    def target_in_odom(self) -> Optional[Tuple[float, float, float]]:
        return self._target_in_odom

    @property
    def traveled_since_fit_m(self) -> float:
        return self._traveled_m

    def reset(self):
        self._target_in_odom = None
        self._confirm_count = 0
        self._locked = False
        self._traveled_m = 0.0
        self._turned_rad = 0.0
        self._confidence = 0.0
        self._last_fit_stamp = None
        self._lock_window = []
        self._lock_frame_info = None
        self._drift_buf = []

    def update_odom(self, stamp_s: float, odom_pose: Tuple[float, float, float]):
        """更新最新 ``odom -> base_link`` 位姿并累积盲区行驶距离/转角。"""
        pose = (float(odom_pose[0]), float(odom_pose[1]), wrap_angle(odom_pose[2]))
        if self._prev_odom_pose is not None:
            dx = pose[0] - self._prev_odom_pose[0]
            dy = pose[1] - self._prev_odom_pose[1]
            dyaw = abs(angle_diff(pose[2], self._prev_odom_pose[2]))
            self._traveled_m += math.hypot(dx, dy)
            self._turned_rad += dyaw
        self._prev_odom_pose = pose
        self._odom_pose = pose
        self._last_odom_stamp = float(stamp_s)

    def update_perception(
        self,
        stamp_s: float,
        fit: FitResult,
        odom_pose: Optional[Tuple[float, float, float]] = None,
    ) -> bool:
        """用单帧拟合结果更新锁定目标；返回本帧是否被接受。"""
        if odom_pose is not None:
            self.update_odom(stamp_s, odom_pose)
        if not fit.ok or fit.confidence < self.params.min_lock_confidence:
            return False

        meas = (float(fit.x), float(fit.y), wrap_angle(fit.yaw))
        if self._target_in_odom is None:
            self._target_in_odom = meas
            self._locked_var_xy = float(fit.var_xy)
            self._locked_var_yaw = float(fit.var_yaw)
            self._confidence = float(fit.confidence)
            self._confirm_count = 1
        else:
            dist = math.hypot(meas[0] - self._target_in_odom[0],
                              meas[1] - self._target_in_odom[1])
            dyaw = abs(angle_diff(meas[2], self._target_in_odom[2]))
            if self._locked and (
                dist > self.params.update_gate_m
                or dyaw > self.params.update_gate_yaw
            ):
                return False

            if self._locked and (
                dist > self.params.lock_hold_gate_m
                or dyaw > self.params.lock_hold_gate_yaw_rad
            ):
                # 可疑漂移帧：只入缓冲、不平滑；连续一致才重锁。
                self._drift_buf.append(meas)
                n_confirm = max(2, int(self.params.drift_confirm_frames))
                if len(self._drift_buf) > n_confirm:
                    self._drift_buf.pop(0)
                if len(self._drift_buf) >= n_confirm and self._drift_buf_consistent():
                    self._target_in_odom = self._drift_buf_median()
                    self._drift_buf = []
                    self._traveled_m = 0.0
                    self._turned_rad = 0.0
                    self._last_fit_stamp = float(stamp_s)
                    return True
                return False
            self._drift_buf = []

            a = self.params.smooth_alpha
            nx = (1.0 - a) * self._target_in_odom[0] + a * meas[0]
            ny = (1.0 - a) * self._target_in_odom[1] + a * meas[1]
            nyaw = wrap_angle(
                self._target_in_odom[2] + a * angle_diff(meas[2], self._target_in_odom[2])
            )
            self._target_in_odom = (nx, ny, nyaw)
            self._locked_var_xy = (1.0 - a) * self._locked_var_xy + a * float(fit.var_xy)
            self._locked_var_yaw = (1.0 - a) * self._locked_var_yaw + a * float(fit.var_yaw)
            self._confidence = max(self._confidence * 0.5 + 0.5 * float(fit.confidence),
                                   float(fit.confidence))
            self._confirm_count += 1

        # 每个被接受的帧都进一致性窗口（无论是否已到确认帧数），否则窗口永远凑不满。
        self._lock_window.append((float(fit.x), float(fit.y), wrap_angle(fit.yaw),
                                  bool(fit.partial), float(fit.span_x), float(fit.span_y)))
        n_req = max(2, int(self.params.lock_confirm_frames))
        if len(self._lock_window) > n_req:
            self._lock_window.pop(0)

        if (not self._locked
                and self._confirm_count >= self.params.lock_confirm_frames):
            if self._lock_quality_ok():
                self._locked = True
                # 锁定瞬间用通过质量门的干净帧覆写锁点：锁定前的 EMA 里还残留着
                # partial 残片帧（err 0.3~0.4 m）的历史污染，若沿用，锁点会被毒化，
                # 且锁定后紧门限（lock_hold_gate）会把真正的好帧挡在外面，无法自愈。
                self._target_in_odom = self._lock_window_pose()
                self._drift_buf = []

        self._traveled_m = 0.0
        self._turned_rad = 0.0
        self._last_fit_stamp = float(stamp_s)
        return True

    def _drift_buf_median(self) -> Tuple[float, float, float]:
        """可疑帧缓冲的中位位姿（航向取圆均值）。"""
        xs = sorted(m[0] for m in self._drift_buf)
        ys = sorted(m[1] for m in self._drift_buf)
        yaw = math.atan2(sum(math.sin(m[2]) for m in self._drift_buf),
                         sum(math.cos(m[2]) for m in self._drift_buf))
        return (xs[len(xs) // 2], ys[len(ys) // 2], wrap_angle(yaw))

    def _drift_buf_consistent(self) -> bool:
        """缓冲内所有帧都与其中位数一致（沿用锁定质量门的互差阈值）。"""
        med = self._drift_buf_median()
        for m in self._drift_buf:
            if (math.hypot(m[0] - med[0], m[1] - med[1]) > self.params.lock_consistency_m
                    or abs(angle_diff(m[2], med[2])) > self.params.lock_consistency_yaw_rad):
                return False
        return True

    def _lock_quality_ok(self) -> bool:
        """gate_N2 + 完整帧双保险；通过则记录被锁帧的 span/partial。"""
        n_req = max(2, int(self.params.lock_confirm_frames))
        if len(self._lock_window) < n_req:
            return False
        for a in self._lock_window:
            for b in self._lock_window:
                if (math.hypot(a[0] - b[0], a[1] - b[1]) > self.params.lock_consistency_m
                        or abs(angle_diff(a[2], b[2])) > self.params.lock_consistency_yaw_rad):
                    return False
        if self.params.require_full_frame_for_lock and any(w[3] for w in self._lock_window):
            return False
        self._lock_frame_info = self._lock_window[-1][3:]
        return True

    def _lock_window_pose(self) -> Tuple[float, float, float]:
        """锁定窗口内干净帧的均值位姿（航向取圆均值）。

        方差取「拟合方差 EMA」与「窗口离散度」的较大者：两帧窗口的离散度
        本身不是方差估计，不能用它替代拟合方差。
        """
        w = self._lock_window
        n = float(len(w))
        x = sum(f[0] for f in w) / n
        y = sum(f[1] for f in w) / n
        yaw = math.atan2(sum(math.sin(f[2]) for f in w),
                         sum(math.cos(f[2]) for f in w))
        disp_xy = sum((f[0] - x) ** 2 + (f[1] - y) ** 2 for f in w) / n
        disp_yaw = sum(angle_diff(f[2], yaw) ** 2 for f in w) / n
        self._locked_var_xy = max(self._locked_var_xy, disp_xy)
        self._locked_var_yaw = max(self._locked_var_yaw, disp_yaw)
        return (x, y, wrap_angle(yaw))

    @property
    def lock_frame_info(self):
        """锁定瞬间被锁帧的 (partial, span_x, span_y)；未锁定返回 None。"""
        return self._lock_frame_info

    def predict_relative_pose(
        self,
        stamp_s: float,
        station_in_target: Optional[Tuple[float, float, float]] = None,
        stale_perception_s: float = 0.25,
    ) -> Optional[RelativePoseEstimate]:
        """根据锁定的 ``T_odom_target`` 与最新里程计推算相对位姿。

        - 当 ``station_in_target`` 为 None 时，输出 ``base_link`` 在 ``target`` 下的位姿；
        - 当提供了 ``station_in_target``（当前站位的 ``nominal_pose``），
          输出 ``base_link`` 在 ``station`` 下的位姿（直接对齐 P1 接口）。
        """
        if not self._locked or self._target_in_odom is None or self._odom_pose is None:
            return None

        base_in_target = between_se2(self._target_in_odom, self._odom_pose)
        if station_in_target is not None:
            pose_out = between_se2(station_in_target, base_in_target)
            frame_id = "station"
        else:
            pose_out = base_in_target
            frame_id = "target"

        sigma_xy_drift = self.params.odom_drift_xy_per_m * self._traveled_m
        sigma_yaw_drift = (
            self.params.odom_drift_yaw_per_m * self._traveled_m
            + self.params.odom_drift_yaw_per_rad * self._turned_rad
        )
        var_xy = min(self.params.max_var_xy,
                     self._locked_var_xy + sigma_xy_drift * sigma_xy_drift)
        var_yaw = min(self.params.max_var_yaw,
                      self._locked_var_yaw + sigma_yaw_drift * sigma_yaw_drift)

        blind = (
            self._last_fit_stamp is None
            or (float(stamp_s) - self._last_fit_stamp) > float(stale_perception_s)
        )
        return RelativePoseEstimate(
            valid=True,
            frame_id=frame_id,
            pose_in_frame=pose_out,
            target_in_odom=self._target_in_odom,
            var_xy=float(var_xy),
            var_yaw=float(var_yaw),
            locked=True,
            blind_reckoning=blind,
            traveled_since_fit_m=float(self._traveled_m),
            turned_since_fit_rad=float(self._turned_rad),
            confidence=float(self._confidence),
        )
