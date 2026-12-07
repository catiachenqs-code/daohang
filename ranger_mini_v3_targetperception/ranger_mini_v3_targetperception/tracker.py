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
    smooth_alpha: float = 0.35
    update_gate_m: float = 0.25             # 假设值：锁定后单帧跳变门限
    update_gate_yaw: float = 0.35           # 假设值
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

        if self._confirm_count >= self.params.lock_confirm_frames:
            self._locked = True

        self._traveled_m = 0.0
        self._turned_rad = 0.0
        self._last_fit_stamp = float(stamp_s)
        return True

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
