"""对接速度控制器（纯 Python + numpy，不依赖 ROS）。

两种模式，由 ``lateral_enabled`` 切换：

1. ``lateral_enabled=False``（默认，仿真底盘等效模型）：
   只能前后 + 转向。目标在前方时用“转-走-转”极坐标律：先原地转，
   航向对准后前进；接近目标后原地转到目标朝向。目标在正后方
   （|bearing| > 2.4 rad 且距离 > 6 cm）时直接低速倒车，倒车增益把
   方位角稳定在 π；进入 3 cm 后关闭倒车并原地对朝向。倒车只在远离
   目标时启用、且带滞回，近目标不再来回倒车。``vy`` 恒为 0。
2. ``lateral_enabled=True``（真车蟹行）：
   在 base_link 下对 (ex, ey, eyaw) 做比例控制，三轴同时输出。

所有输出都过“阶段限速 + 加速度斜坡 + 死区”。速度上限、加速度、死区
均为假设值（仓库内无实测依据），由 yaml 参数覆盖。
"""
import math

import numpy as np

from .se2 import angle_diff, wrap_angle


class DockingController:
    """把当前位姿/目标位姿映射为 (vx, vy, wz)。"""

    def __init__(
            self,
            lateral_enabled=False,
            max_linear_approach=0.20,   # m/s，粗接近
            max_linear_fine=0.05,       # m/s，精对准
            max_angular=0.30,           # rad/s
            max_linear_accel=0.30,      # m/s^2
            max_angular_accel=0.60,     # rad/s^2
            kp_xy=1.0,                  # 全向位置增益 1/s
            kp_yaw=1.5,                 # 全向/最终朝向增益 1/s
            k_distance=1.0,             # 非全向前进增益 1/s
            k_heading=1.5,              # 非全向转向增益 1/s
            pos_deadband=0.005,         # m
            yaw_deadband=0.01,          # rad
            turn_threshold=0.60,        # rad，超过则先原地转
            drive_threshold=0.30,       # rad，转到位后恢复前进（滞回）
            linear_stop_distance=0.03,  # m，此距离内只转不走
            bearing_filter_alpha=0.50,  # 方位角低通系数，0=关闭
            reverse_enter_angle=2.40,   # rad，目标更靠后时允许倒车
            reverse_exit_angle=1.80,    # rad，倒车退出滞回
            reverse_min_distance=0.06,  # m，近目标禁止倒车
            stop_hysteresis=0.03,       # m，位置到位锁存的释放滞回
            stop_confirm_frames=4,      # 连续多少帧满足才切换锁存（抗噪声）
    ):
        self.lateral_enabled = bool(lateral_enabled)
        self.max_linear_approach = float(max_linear_approach)
        self.max_linear_fine = float(max_linear_fine)
        self.max_angular = float(max_angular)
        self.max_linear_accel = float(max_linear_accel)
        self.max_angular_accel = float(max_angular_accel)
        self.kp_xy = float(kp_xy)
        self.kp_yaw = float(kp_yaw)
        self.k_distance = float(k_distance)
        self.k_heading = float(k_heading)
        self.pos_deadband = float(pos_deadband)
        self.yaw_deadband = float(yaw_deadband)
        self.turn_threshold = float(turn_threshold)
        self.drive_threshold = float(drive_threshold)
        self.linear_stop_distance = float(linear_stop_distance)
        self.bearing_filter_alpha = float(bearing_filter_alpha)
        self.reverse_enter_angle = float(reverse_enter_angle)
        self.reverse_exit_angle = float(reverse_exit_angle)
        self.reverse_min_distance = float(reverse_min_distance)
        self.stop_hysteresis = float(stop_hysteresis)
        self.stop_confirm_frames = max(1, int(stop_confirm_frames))

        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._turning = True   # 非全向子状态：初始先对准航向
        self._reversing = False
        self._position_done = False  # 平面位置已进入停止半径（锁存）
        self._near_count = 0
        self._far_count = 0
        self._bearing_filt = None
        self.mode = "idle"

    def reset(self):
        """清空斜坡状态与子状态（估计丢失/重新进入时调用）。"""
        self._vx = 0.0
        self._vy = 0.0
        self._wz = 0.0
        self._turning = True
        self._reversing = False
        self._position_done = False
        self._near_count = 0
        self._far_count = 0
        self._bearing_filt = None
        self.mode = "idle"

    def _cap_linear(self, vx, vy, limit):
        """按向量模长限制线速度，保持方向。"""
        norm = math.hypot(vx, vy)
        if norm > limit > 0.0:
            scale = limit / norm
            return vx * scale, vy * scale
        return vx, vy

    def _ramp(self, target, current, max_delta):
        return current + max(-max_delta, min(max_delta, target - current))

    def step(self, pose, target, dt, fine=False, stop_radius=None,
             release_radius=None):
        """计算一帧速度指令。

        参数
        ----
        pose, target : [x, y, yaw]，同一坐标系，米/弧度。
        dt : 距上一帧的秒数；非正或过大时会被夹到 [1e-3, 0.5]。
        fine : True 用精对准限速，False 用粗接近限速。
        stop_radius : 非全向模式的位置停止半径（米）。精对准时应传
            ``tol_xy * fine_margin``：一旦进入该半径就锁存为“只对朝向”，
            不再追逐带噪声的方位角，避免目标附近极限环。None 用
            ``linear_stop_distance``。
        release_radius : 释放位置锁存的距离（米）。精对准时应传真实容差
            ``tol_xy``，让锁存能容忍估计噪声；仅当明确跑到容差外才重新
            起步。None 用 ``stop_radius + stop_hysteresis``。

        返回 ``(vx, vy, wz)`` 三个 float。
        """
        dt = float(dt)
        if not math.isfinite(dt) or dt <= 0.0:
            dt = 1e-3
        dt = min(dt, 0.5)

        pose = np.asarray(pose, dtype=float).reshape(3)
        target = np.asarray(target, dtype=float).reshape(3)
        dx = target[0] - pose[0]
        dy = target[1] - pose[1]
        d = math.hypot(dx, dy)
        yaw_err = angle_diff(target[2], pose[2])
        max_lin = self.max_linear_fine if fine else self.max_linear_approach

        # 已进入死区：直接保持零速（由状态机去判定成功）。
        if d <= self.pos_deadband and abs(yaw_err) <= self.yaw_deadband:
            self._vx = self._vy = self._wz = 0.0
            self.mode = "hold"
            return 0.0, 0.0, 0.0

        stop_d = (self.linear_stop_distance if stop_radius is None
                  else float(stop_radius))
        release_d = (stop_d + self.stop_hysteresis
                     if release_radius is None else float(release_radius))
        if self.lateral_enabled:
            vx, vy, wz = self._omni(dx, dy, pose[2], yaw_err)
            mode = "omni"
        else:
            vx, vy, wz = self._differential(
                d, dx, dy, pose[2], yaw_err, stop_d, release_d)
            mode = self.mode

        vx, vy = self._cap_linear(vx, vy, max_lin)
        wz = max(-self.max_angular, min(self.max_angular, wz))

        # 死区间隙：位置到位后不再平移，只保留必要转向。
        if d <= self.pos_deadband:
            vx = vy = 0.0
        # 注意：非全向模式的 wz 由方位角 bearing 驱动，不能用最终朝向误差
        # （yaw_err）做死区，否则“目标在正后方但朝向已对”时永远不转向。
        if self.lateral_enabled and abs(yaw_err) <= self.yaw_deadband:
            wz = 0.0

        # 加速度斜坡（分别限幅），避免速度阶跃。
        dv = self.max_linear_accel * dt
        dw = self.max_angular_accel * dt
        self._vx = self._ramp(vx, self._vx, dv)
        self._vy = self._ramp(vy, self._vy, dv)
        self._wz = self._ramp(wz, self._wz, dw)
        self.mode = mode
        return float(self._vx), float(self._vy), float(self._wz)

    def _omni(self, dx, dy, yaw, yaw_err):
        """全向模式：把世界系误差转到 base_link，再分轴 P 控制。"""
        c = math.cos(yaw)
        s = math.sin(yaw)
        ex = c * dx + s * dy
        ey = -s * dx + c * dy
        vx = self.kp_xy * ex
        vy = self.kp_xy * ey
        wz = self.kp_yaw * yaw_err
        return vx, vy, wz

    def _differential(self, d, dx, dy, yaw, yaw_err, stop_d, release_d):
        """非全向模式：前方目标转-走-转；正后方目标低速倒车。

        位置与朝向分两段处理：未进入停止半径前只关心“把位置开过去”，
        进入后锁存为“只对朝向”。锁存带滞回，并且在对准后若仍在半径外
        会重新开始平移，避免卡在半径边缘。
        """
        # 锁存需要连续 N 帧确认，释放同样需要连续 N 帧“真的在半径外”，
        # 否则单帧噪声就会让“对准 ↔ 前进”来回切换（极限环）。
        if not self._position_done:
            self._near_count = self._near_count + 1 if d <= stop_d else 0
            if self._near_count >= self.stop_confirm_frames:
                self._position_done = True
                self._near_count = 0
                self._far_count = 0
        else:
            # 只有明确跑到容差外才释放锁存；朝向对准后即使位置估计在
            # 半径边缘抖动，也不再重新起步（否则会“对准↔转向”振荡）。
            far = d > release_d
            self._far_count = self._far_count + 1 if far else 0
            if self._far_count >= self.stop_confirm_frames:
                self._position_done = False
                self._far_count = 0
                self._near_count = 0
                # 锁存期间方位角低通不再更新；释放时清空，避免拿过期方位角起步
                # （fix3 case_2：估计跳变释放锁存后首帧按旧方位角转向）。
                self._bearing_filt = None

        if self._position_done:
            self._turning = True
            self._reversing = False
            self.mode = "diff_align"
            if abs(yaw_err) <= self.yaw_deadband:
                return 0.0, 0.0, 0.0
            return 0.0, 0.0, self.k_heading * yaw_err

        bearing = wrap_angle(math.atan2(dy, dx) - yaw)

        # 方位角低通：抑制估计噪声引起的左右摆动（极限环）。
        if self.bearing_filter_alpha > 0.0:
            if self._bearing_filt is None:
                self._bearing_filt = bearing
            else:
                a = min(1.0, self.bearing_filter_alpha)
                self._bearing_filt = wrap_angle(
                    self._bearing_filt + a * wrap_angle(
                        bearing - self._bearing_filt))
            bearing = self._bearing_filt
        else:
            self._bearing_filt = bearing

        # 倒车判据（带滞回）：目标在正后方且距离够远才倒；一旦进入
        # 3 cm 或方位角回到 1.8 rad 内就退出，防止目标附近来回倒车。
        if not self._reversing:
            if (abs(bearing) > self.reverse_enter_angle
                    and d > self.reverse_min_distance):
                self._reversing = True
        elif (abs(bearing) < self.reverse_exit_angle
              or d <= stop_d * 1.5):
            self._reversing = False

        if self._reversing:
            # 倒车时把“目标在正后方”作为平衡点：e=0 表示方位角恰为 π。
            e = wrap_angle(bearing - math.pi)
            vx = -max(0.0, self.k_distance * d * math.cos(e))
            wz = self.k_heading * e
            self._turning = True  # 退出倒车后先重新对准再前进
            self.mode = "diff_reverse"
            return vx, 0.0, wz

        # 子状态滞回：远离目标时先转，转到 drive_threshold 内再走；
        # 前进中航向偏出 turn_threshold 则重新转。避免“走一下转一下”抖动。
        if self._turning:
            if abs(bearing) <= self.drive_threshold:
                self._turning = False
        elif abs(bearing) > self.turn_threshold:
            self._turning = True

        if self._turning:
            self.mode = "diff_turn"
            return 0.0, 0.0, self.k_heading * bearing

        self.mode = "diff_drive"
        vx = self.k_distance * d * math.cos(bearing)
        vx = max(0.0, vx)  # 前进档不倒车
        wz = self.k_heading * bearing
        return vx, 0.0, wz
