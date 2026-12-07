#!/usr/bin/env python3
"""``docking_node``：``DockToStation`` 动作服务器（ROS 薄适配层）。

职责边界：
- ``PHASE_STAGING``：用 Nav2 ``NavigateToPose`` 到 ``station.staging_pose``；
- 之后以 ``control_hz`` 运行 ``DockingSequencer``（纯状态机）：
  ``SETTLING → APPROACH → FINE_ALIGN → VERIFY → DONE``；
- 位姿估计来自两条来源：TF（``pose_frame`` → ``base_frame``，即 AMCL）与
  可选相对位姿话题（base_link 在站位系下的位姿），经 ``MultiSourceFuser``
  按方差加权融合后喂给状态机；相对源未启用时行为与只跑 TF 完全一致；
- 速度发布到 ``cmd_vel_topic``；任何结束/取消/异常路径都发零速度。

算法本体在 ``se2`` / ``pose_fusion`` / ``pose_source`` / ``controller`` /
``sequencer``，本文件只做参数、TF、话题、动作和消息的适配。
"""
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

try:  # Humble 下 RCLError 只从 pybind11 模块导出，没有公开别名
    from rclpy._rclpy_pybind11 import RCLError as _RCLError
except Exception:  # pragma: no cover - 老版本 rclpy 没有该导出
    _RCLError = RuntimeError

from ranger_mini_v3_interfaces.action import DockToStation
from ranger_mini_v3_interfaces.msg import DockingResult, Station

from .controller import DockingController
from .pose_fusion import PoseFuser
from .pose_source import (SOURCE_RELATIVE, SOURCE_TF, MultiSourceFuser,
                          station_pose_to_frame, variance_from_covariance)
from .se2 import angle_diff, distance, wrap_angle
from .sequencer import (FAIL_ABORTED, FAIL_INVALID_GOAL, FAIL_STAGING,
                        DockingSequencer)

# 参数名 -> 默认值。所有速度/时间参数均为假设值，见 README。
_PARAMS = [
    ("action_name", "/dock_to_station"),
    ("cmd_vel_topic", "/cmd_vel"),
    ("pose_frame", "map"),
    ("base_frame", "base_link"),
    ("nav_action_name", "navigate_to_pose"),
    ("nav_frame", "map"),
    ("control_hz", 20.0),
    ("staging_timeout_s", 120.0),
    ("nav_server_timeout_s", 5.0),
    ("tf_timeout_s", 0.20),
    # 控制器
    ("lateral_enabled", False),
    ("max_linear_approach", 0.20),
    ("max_linear_fine", 0.05),
    ("max_angular", 0.30),
    ("max_linear_accel", 0.30),
    ("max_angular_accel", 0.60),
    ("kp_xy", 1.0),
    ("kp_yaw", 1.5),
    ("k_distance", 1.0),
    ("k_heading", 1.5),
    ("pos_deadband", 0.005),
    ("yaw_deadband", 0.01),
    ("turn_threshold", 0.60),
    ("drive_threshold", 0.30),
    ("linear_stop_distance", 0.03),
    ("bearing_filter_alpha", 0.50),
    ("reverse_enter_angle", 2.40),
    ("reverse_exit_angle", 1.80),
    ("reverse_min_distance", 0.06),
    ("stop_hysteresis", 0.03),
    ("stop_confirm_frames", 4),
    # 融合
    ("fusion_window_s", 0.50),
    ("fusion_min_frames", 8),
    ("fusion_stale_s", 0.25),
    ("fusion_mad_k", 3.0),
    ("fusion_min_gate_m", 0.30),
    # 相对位姿来源（P1 / L2）。topic 为空 = 不订阅，行为与只跑 TF 一致。
    ("relative_pose_topic", ""),
    ("relative_stale_s", 0.30),
    ("relative_min_frames", 3),
    ("relative_priority_gain", 10.0),
    # 假设值：0.02 m / 0.02 rad 先验，来自蒙特卡洛估算与 L2 拟合的量级，待标定
    ("relative_var_xy_default", 0.0004),
    ("relative_var_yaw_default", 0.0004),
    # 观测方差超过该值的相对位姿帧不参与融合（0.10 m / 0.10 rad）
    ("relative_max_var_xy", 0.0100),
    ("relative_max_var_yaw", 0.0100),
    # 假设值：AMCL TF 兜底降权（0.20 m / 0.10 rad 先验标准差）
    ("tf_var_xy", 0.0400),
    ("tf_var_yaw", 0.0100),
    ("fusion_var_floor", 1e-6),
    # 站位系原点取 nominal_pose（假设约定）
    ("station_frame_from_nominal", True),
    # L2 相对源中途丢失时，用 odom 锁定推算继续完成最后一段【假设值】
    ("odom_frame", "odom"),
    ("enable_odom_lock", True),
    ("odom_lock_max_travel_m", 1.50),
    ("odom_drift_xy_per_m", 0.02),
    ("odom_drift_yaw_per_m", 0.02),
    ("active_station_topic", "/docking/active_station"),
    ("arm_stowed_topic", "/arm/stowed"),
    # 状态机
    ("coarse_radius", 0.30),
    ("fine_margin", 0.85),
    ("settling_min_frames", 5),
    ("settling_time_s", 0.50),
    ("hold_time_s", 2.00),
    ("total_timeout_s", 120.0),
    ("lost_timeout_s", 1.00),
    ("fine_timeout_s", 30.0),
    ("stagnation_window_s", 8.0),
    ("stagnation_progress_m", 0.01),
    ("stagnation_min_distance_m", 0.05),
    ("max_verify_retries", 5),
    ("verify_grace_s", 0.30),
    ("release_margin_m", 0.05),
    ("max_fusion_dispersion_m", 0.15),
    ("max_fusion_yaw_dispersion", 0.08),
]


def _yaw_from_quaternion(q):
    """四元数 → yaw（绕 +Z），处理非单位/近奇异输入。"""
    x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        raise ValueError("四元数模长接近 0")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def _quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def _stamp_now(node):
    return node.get_clock().now().to_msg()


class DockingNode(Node):
    """单目标、非重入的 DockToStation 动作服务器。"""

    def __init__(self):
        super().__init__("docking_node")
        # rclpy 会为 use_sim_time 自动声明参数，重复 declare 会抛异常。
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        for name, default in _PARAMS:
            self.declare_parameter(name, default)

        self._cb_group = ReentrantCallbackGroup()
        self._busy_lock = threading.Lock()
        self._busy = False

        self._cmd_pub = self.create_publisher(
            Twist, self._p("cmd_vel_topic"), 10)
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._nav_client = ActionClient(
            self, NavigateToPose, self._p("nav_action_name"),
            callback_group=self._cb_group)

        self._action_server = ActionServer(
            self, DockToStation, self._p("action_name"),
            execute_callback=self._execute,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group)

        # 相对位姿来源：topic 为空表示未配置，不订阅、不参与融合。
        self._relative_lock = threading.Lock()
        self._relative_sample = None   # (stamp_s, pose[3], var_xy, var_yaw, frame_id)
        self._relative_reject_logged = False
        self._relative_sub = None
        self._relative_topic = str(self._p("relative_pose_topic") or "").strip()
        if self._relative_topic:
            self._relative_sub = self.create_subscription(
                PoseWithCovarianceStamped, self._relative_topic,
                self._on_relative_pose, 10,
                callback_group=self._cb_group)

        # 机械臂收起联锁：/arm/stowed == False 时一律输出零速。
        self._arm_lock = threading.Lock()
        self._arm_stowed = True
        stowed_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._active_station_pub = self.create_publisher(
            Station, self._p("active_station_topic"), stowed_qos)
        arm_topic = str(self._p("arm_stowed_topic") or "").strip()
        if arm_topic:
            self.create_subscription(
                Bool, arm_topic, self._on_arm_stowed, stowed_qos,
                callback_group=self._cb_group)

        self.get_logger().info(
            f"docking_node 就绪：action={self._p('action_name')} "
            f"cmd_vel={self._p('cmd_vel_topic')} "
            f"tf={self._p('pose_frame')}->{self._p('base_frame')} "
            f"relative_pose={self._relative_topic or '<未启用>'} "
            f"lateral_enabled={bool(self._p('lateral_enabled'))}")

    def _p(self, name):
        return self.get_parameter(name).value

    # ---------------------------------------------------------------- 动作回调
    def _goal_callback(self, goal_request):
        """只接一个目标；目标合理性在 execute 中判定并回 FAIL_INVALID_GOAL。"""
        with self._busy_lock:
            if self._busy:
                self.get_logger().warn("已有对接目标在执行，拒绝新目标")
                return GoalResponse.REJECT
            self._busy = True
        return GoalResponse.ACCEPT

    def _cancel_callback(self, goal_handle):
        self.get_logger().info("收到取消请求")
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        try:
            result = self._run(goal_handle)
        except Exception as exc:  # 任何异常都不能留下运动指令
            self.get_logger().error(f"对接执行异常：{exc}")
            self._publish_zero()
            result = self._make_result(
                goal_handle.request.station, success=False,
                failure_reason=FAIL_ABORTED,
                detail=f"内部异常：{type(exc).__name__}: {exc}",
                duration_s=0.0)
            goal_handle.abort()
            return self._action_result(result)
        finally:
            self._publish_zero()
            with self._busy_lock:
                self._busy = False

        if result.success:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        return self._action_result(result)

    @staticmethod
    def _action_result(docking_result):
        """动作回调必须返回 ``DockToStation.Result``（内含 DockingResult）。"""
        wrapped = DockToStation.Result()
        wrapped.result = docking_result
        return wrapped

    # ---------------------------------------------------------------- 主流程
    def _run(self, goal_handle):
        station = goal_handle.request.station
        t0 = self._now()
        nominal = self._validate_and_convert(
            station, bool(goal_handle.request.skip_staging))
        if nominal is None:
            return self._make_result(
                station, success=False, failure_reason=FAIL_INVALID_GOAL,
                detail="目标非法：容差非正、位姿非有限或坐标系不可用",
                duration_s=self._now() - t0)

        target_pose, tol_xy, tol_yaw = nominal
        station_in_frame = Station()
        station_in_frame.id = int(station.id)
        station_in_frame.tol_xy = float(tol_xy)
        station_in_frame.tol_yaw = float(tol_yaw)
        station_in_frame.node_ids = list(station.node_ids)
        station_in_frame.nominal_pose.header.stamp = _stamp_now(self)
        station_in_frame.nominal_pose.header.frame_id = self._p("pose_frame")
        station_in_frame.nominal_pose.pose.position.x = float(target_pose[0])
        station_in_frame.nominal_pose.pose.position.y = float(target_pose[1])
        _, _, qz, qw = _quaternion_from_yaw(target_pose[2])
        station_in_frame.nominal_pose.pose.orientation.z = qz
        station_in_frame.nominal_pose.pose.orientation.w = qw
        self._active_station_pub.publish(station_in_frame)

        controller = self._build_controller()
        fuser = self._build_fusers()
        seq = DockingSequencer(
            target_pose=target_pose,
            tol_xy=tol_xy,
            tol_yaw=tol_yaw,
            controller=controller,
            coarse_radius=float(self._p("coarse_radius")),
            fine_margin=float(self._p("fine_margin")),
            settling_min_frames=int(self._p("settling_min_frames")),
            settling_time_s=float(self._p("settling_time_s")),
            hold_time_s=float(self._p("hold_time_s")),
            total_timeout_s=float(self._p("total_timeout_s")),
            lost_timeout_s=float(self._p("lost_timeout_s")),
            fine_timeout_s=float(self._p("fine_timeout_s")),
            stagnation_window_s=float(self._p("stagnation_window_s")),
            stagnation_progress_m=float(self._p("stagnation_progress_m")),
            stagnation_min_distance_m=float(self._p("stagnation_min_distance_m")),
            max_verify_retries=int(self._p("max_verify_retries")),
            verify_grace_s=float(self._p("verify_grace_s")),
            release_margin_m=float(self._p("release_margin_m")),
            max_fusion_dispersion_m=float(
                self._p("max_fusion_dispersion_m")),
            max_fusion_yaw_dispersion=float(
                self._p("max_fusion_yaw_dispersion")),
            nominal_dt=1.0 / max(1.0, float(self._p("control_hz"))))

        # ---- PHASE_STAGING
        if not goal_handle.request.skip_staging:
            status = self._navigate_to_staging(goal_handle, t0)
            if status == "canceled":
                seq.cancel(self._now())
                return self._result_from_sequencer(
                    station, seq, None, t0, failed=FAIL_ABORTED,
                    detail="预备导航阶段被取消")
            if status != "succeeded":
                return self._make_result(
                    station, success=False,
                    failure_reason=FAIL_STAGING,
                    detail=f"Nav2 到预备位姿失败：{status}",
                    duration_s=self._now() - t0)

        # ---- SETTLING 起的控制循环
        period = 1.0 / max(1.0, float(self._p("control_hz")))
        # last_pose 优先取最后一次有效的融合估计：成功判定用的就是融合值，
        # 结果里的 final_pose / anchor_err 必须与之同源，否则单帧噪声会让
        # success=true 与 anchor_err > tol 同时出现。从未融合成功才退回原始帧。
        last_pose = None
        last_raw = None
        out = None
        last_log_wall = 0.0
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                seq.cancel(self._now())
                break

            now = self._now()
            pose = self._lookup_base_pose()
            if pose is not None:
                fuser.add(SOURCE_TF, now, pose)
                last_raw = pose
            if self._relative_sub is not None and bool(self._p("enable_odom_lock")):
                odom_pose = self._lookup_odom_pose()
                if odom_pose is not None:
                    fuser.add_odom(now, odom_pose)
            relative = self._relative_pose_in_frame(target_pose)
            if relative is not None:
                rel_pose, rel_var_xy, rel_var_yaw = relative
                fuser.add(SOURCE_RELATIVE, now, rel_pose,
                          var_xy=rel_var_xy, var_yaw=rel_var_yaw)
            estimate = fuser.fuse(now)
            if estimate is not None and estimate.valid and estimate.pose is not None:
                last_pose = tuple(float(v) for v in estimate.pose)

            out = seq.step(now, estimate, arm_stowed=self._is_arm_stowed())
            self._publish_cmd(*out.cmd)
            self._publish_feedback(goal_handle, out)
            # 1 Hz 相位落盘：事后定位极限环/停滞必须能看到 phase、误差、控制器
            # 子状态与下发的速度，否则只能靠 action result 反推。另记录融合
            # 来源与离散度：大角度旋转丢目标时要能区分"真丢"与"离散度门限误杀"。
            wall = time.monotonic()
            if wall - last_log_wall >= 1.0:
                last_log_wall = wall
                cvx, cvy, cwz = out.cmd
                src = str(getattr(estimate, "source", "-") or "-")
                nf = int(getattr(estimate, "n_frames", 0) or 0)
                dp = float(getattr(estimate, "pos_dispersion", float("nan")))
                dy = float(getattr(estimate, "yaw_dispersion", float("nan")))
                reason = str(getattr(estimate, "reason", "") or "")[:48]
                self.get_logger().info(
                    "对接 t=%.1fs phase=%d err=%.3fm/%.3frad mode=%s "
                    "cmd=(%.3f,%.3f,%.3f) src=%s nf=%d dp=%.3f dy=%.3f%s %s"
                    % (now - t0, int(out.phase), float(out.err_pos),
                       float(out.err_yaw), str(getattr(controller, "mode", "-")),
                       float(cvx), float(cvy), float(cwz),
                       src, nf, dp, dy,
                       (" why=" + reason) if reason else "",
                       str(out.detail)))
            if out.done:
                break
            # 用墙钟节拍保证控制周期；仿真时钟暂停时也不会卡死循环。
            time.sleep(period)

        self._publish_zero()
        if out is None:
            out = seq.step(self._now(), None)
        return self._result_from_sequencer(
            station, seq, last_pose if last_pose is not None else last_raw, t0,
            failed=seq.failure_reason, detail=seq.detail)

    # ---------------------------------------------------------------- 目标校验
    def _validate_and_convert(self, station, skip_staging):
        """校验目标并把 nominal/staging 统一到 pose_frame。

        返回 ``(nominal_pose[3], tol_xy, tol_yaw)``；非法时返回 None。
        """
        tol_xy = float(station.tol_xy)
        tol_yaw = float(station.tol_yaw)
        if not (math.isfinite(tol_xy) and tol_xy > 0.0):
            return None
        if not (math.isfinite(tol_yaw) and tol_yaw > 0.0):
            return None
        nominal = self._pose_stamped_in_frame(
            station.nominal_pose, self._p("pose_frame"))
        if nominal is None or not all(math.isfinite(v) for v in nominal):
            return None
        # 预备位姿只在需要 Nav2 时校验；无效应视为目标非法而非导航失败。
        staging = station.staging_pose
        if not skip_staging:
            try:
                _yaw_from_quaternion(staging.pose.orientation)
            except ValueError:
                return None
            if not (math.isfinite(float(staging.pose.position.x))
                    and math.isfinite(float(staging.pose.position.y))):
                return None
        return nominal, tol_xy, tol_yaw

    def _pose_stamped_in_frame(self, msg, target_frame):
        """把 PoseStamped 的 SE(2) 位姿转到 target_frame；失败返回 None。"""
        try:
            yaw = _yaw_from_quaternion(msg.pose.orientation)
        except ValueError:
            return None
        x = float(msg.pose.position.x)
        y = float(msg.pose.position.y)
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return None
        source = msg.header.frame_id or self._p("pose_frame")
        if source == target_frame:
            return (x, y, wrap_angle(yaw))
        try:
            tf = self._tf_buffer.lookup_transform(
                target_frame, source, Time(),
                timeout=Duration(seconds=float(self._p("tf_timeout_s"))))
        except TransformException as exc:
            self.get_logger().warn(
                f"无法变换 {source}->{target_frame}: {exc}")
            return None
        ty = _yaw_from_quaternion(tf.transform.rotation)
        tx = float(tf.transform.translation.x)
        tyy = float(tf.transform.translation.y)
        c, s = math.cos(ty), math.sin(ty)
        return (tx + c * x - s * y,
                tyy + s * x + c * y,
                wrap_angle(yaw + ty))

    # ---------------------------------------------------------------- 预备导航
    def _navigate_to_staging(self, goal_handle, t0):
        """阻塞式导航到 staging_pose，返回 succeeded/canceled/超时或失败原因。"""
        staging = self._pose_stamped_in_frame(
            goal_handle.request.station.staging_pose, self._p("nav_frame"))
        if staging is None:
            return "预备位姿无法变换到 Nav2 坐标系"

        if not self._nav_client.wait_for_server(
                timeout_sec=float(self._p("nav_server_timeout_s"))):
            return "Nav2 动作服务器不可用"

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = self._p("nav_frame")
        goal_msg.pose.header.stamp = _stamp_now(self)
        goal_msg.pose.pose.position.x = staging[0]
        goal_msg.pose.pose.position.y = staging[1]
        qx, qy, qz, qw = _quaternion_from_yaw(staging[2])
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw
        _ = (qx, qy)

        send_future = self._nav_client.send_goal_async(goal_msg)
        nav_handle = self._wait_future(
            send_future, float(self._p("nav_server_timeout_s")),
            goal_handle)
        if nav_handle is None:
            return "canceled" if goal_handle.is_cancel_requested \
                else "Nav2 未在超时内接受预备目标"
        if not nav_handle.accepted:
            return "Nav2 拒绝预备目标"

        result_future = nav_handle.get_result_async()
        deadline = time.monotonic() + float(self._p("staging_timeout_s"))
        last_feedback = 0.0
        while not result_future.done():
            if not self._is_arm_stowed():
                nav_handle.cancel_goal_async()
                self._publish_zero()
                return "机械臂未收起，已中止预备导航"
            if goal_handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
                return "canceled"
            if time.monotonic() > deadline:
                nav_handle.cancel_goal_async()
                return f"预备导航超时 {self._p('staging_timeout_s')}s"
            now = time.monotonic()
            if now - last_feedback > 0.5:
                self._publish_staging_feedback(goal_handle, t0)
                last_feedback = now
            time.sleep(0.05)

        wrapped = result_future.result()
        status = wrapped.status if wrapped is not None else None
        if status == GoalStatus.STATUS_SUCCEEDED:
            return "succeeded"
        return f"Nav2 结束状态 {status}"

    def _wait_future(self, future, timeout_s, goal_handle):
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if time.monotonic() > deadline:
                return None
            if goal_handle.is_cancel_requested:
                return None
            time.sleep(0.02)
        return future.result()

    def _publish_staging_feedback(self, goal_handle, t0):
        pose = self._lookup_base_pose()
        err_pos, err_yaw = 0.0, 0.0
        nominal = self._pose_stamped_in_frame(
            goal_handle.request.station.nominal_pose, self._p("pose_frame"))
        if pose is not None and nominal is not None:
            err_pos = distance(pose, nominal)
            err_yaw = abs(angle_diff(nominal[2], pose[2]))
        self._publish_feedback_values(
            goal_handle, DockToStation.Feedback.PHASE_STAGING,
            err_pos, err_yaw, self._now() - t0, "Nav2 导航到预备位姿")

    # ---------------------------------------------------------------- 相对位姿源
    def _on_arm_stowed(self, msg):
        stowed = bool(msg.data)
        with self._arm_lock:
            changed = (stowed != self._arm_stowed)
            self._arm_stowed = stowed
        if not stowed:
            self._publish_zero()
            if changed:
                self.get_logger().warn("收到 /arm/stowed=False，立即零速联锁")

    def _is_arm_stowed(self):
        with self._arm_lock:
            return bool(self._arm_stowed)

    def _on_relative_pose(self, msg):
        """缓存一帧相对位姿（支持 station 系或 pose_frame 系）。"""
        try:
            yaw = _yaw_from_quaternion(msg.pose.pose.orientation)
            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
        except (ValueError, AttributeError):
            return
        if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
            return
        var_xy, var_yaw = variance_from_covariance(
            msg.pose.covariance,
            float(self._p("relative_var_xy_default")),
            float(self._p("relative_var_yaw_default")))
        frame_id = str(getattr(msg.header, "frame_id", "") or "").strip()
        with self._relative_lock:
            self._relative_sample = (self._now(), (x, y, wrap_angle(yaw)),
                                     var_xy, var_yaw, frame_id)

    def _relative_pose_in_frame(self, nominal):
        """取最新相对位姿并转到 pose_frame；过期/方差过大/未配置时返回 None。

        支持 ``station``（经 ``nominal`` 转到 ``pose_frame``）和与 ``pose_frame``
        相同的坐标系（如 L2 目标感知发来的 ``target`` 系）。
        """
        if self._relative_sub is None:
            return None
        with self._relative_lock:
            sample = self._relative_sample
        if sample is None:
            return None
        stamp, pose_rel, var_xy, var_yaw, frame_id = sample
        if self._now() - stamp > float(self._p("relative_stale_s")):
            return None
        if (var_xy > float(self._p("relative_max_var_xy"))
                or var_yaw > float(self._p("relative_max_var_yaw"))):
            if not self._relative_reject_logged:
                self._relative_reject_logged = True
                self.get_logger().warn(
                    f"相对位姿方差过大被丢弃：var_xy={var_xy:.4f} "
                    f"var_yaw={var_yaw:.4f}")
            return None
        pose_frame = str(self._p("pose_frame") or "").strip()
        if frame_id and frame_id == pose_frame:
            return tuple(pose_rel), var_xy, var_yaw
        if frame_id and frame_id != "station":
            converted = self._pose_between_frames(pose_rel, frame_id, pose_frame)
            if converted is not None:
                return converted, var_xy, var_yaw
            return None
        if not bool(self._p("station_frame_from_nominal")):
            return tuple(pose_rel), var_xy, var_yaw
        return station_pose_to_frame(pose_rel, nominal), var_xy, var_yaw

    def _build_fusers(self):
        """构造多来源融合器：TF 恒有；相对源仅在配置了话题时接入。"""
        tf_fuser = PoseFuser(
            window_s=float(self._p("fusion_window_s")),
            min_frames=int(self._p("fusion_min_frames")),
            stale_s=float(self._p("fusion_stale_s")),
            mad_k=float(self._p("fusion_mad_k")),
            min_gate_m=float(self._p("fusion_min_gate_m")))
        fusers = {SOURCE_TF: tf_fuser}
        priors = {SOURCE_TF: (float(self._p("tf_var_xy")),
                              float(self._p("tf_var_yaw")))}
        if self._relative_sub is not None:
            fusers[SOURCE_RELATIVE] = PoseFuser(
                window_s=float(self._p("fusion_window_s")),
                min_frames=int(self._p("relative_min_frames")),
                stale_s=float(self._p("relative_stale_s")),
                mad_k=float(self._p("fusion_mad_k")),
                min_gate_m=float(self._p("fusion_min_gate_m")))
            priors[SOURCE_RELATIVE] = (
                float(self._p("relative_var_xy_default")),
                float(self._p("relative_var_yaw_default")))
        return MultiSourceFuser(
            fusers, priors=priors,
            priority_gain=float(self._p("relative_priority_gain")),
            var_floor=float(self._p("fusion_var_floor")),
            enable_odom_lock=bool(self._p("enable_odom_lock")),
            odom_lock_max_travel_m=float(self._p("odom_lock_max_travel_m")),
            odom_drift_xy_per_m=float(self._p("odom_drift_xy_per_m")),
            odom_drift_yaw_per_m=float(self._p("odom_drift_yaw_per_m")))

    # ---------------------------------------------------------------- 位姿/消息
    def _lookup_pose(self, target_frame, source_frame, timeout_s=None):
        to = float(self._p("tf_timeout_s")) if timeout_s is None else float(timeout_s)
        try:
            tf = self._tf_buffer.lookup_transform(
                target_frame, source_frame, Time(),
                timeout=Duration(seconds=to))
        except TransformException:
            return None
        try:
            yaw = _yaw_from_quaternion(tf.transform.rotation)
        except ValueError:
            return None
        pose = (float(tf.transform.translation.x),
                float(tf.transform.translation.y),
                wrap_angle(yaw))
        if not all(math.isfinite(v) for v in pose):
            return None
        return pose

    def _lookup_base_pose(self):
        return self._lookup_pose(self._p("pose_frame"), self._p("base_frame"))

    def _lookup_odom_pose(self):
        odom_frame = str(self._p("odom_frame") or "").strip()
        if not odom_frame:
            return None
        return self._lookup_pose(odom_frame, self._p("base_frame"), timeout_s=0.0)

    def _result_from_sequencer(self, station, seq, last_pose, t0,
                               failed=0, detail=""):
        """由状态机终态组装 DockingResult；final_pose 转到 nominal 坐标系。"""
        result = self._make_result(
            station, success=bool(seq.success),
            failure_reason=int(failed) if not seq.success else 0,
            detail=detail,
            duration_s=self._now() - t0)
        if last_pose is not None:
            nominal_frame = station.nominal_pose.header.frame_id or \
                self._p("pose_frame")
            converted = self._pose_between_frames(
                last_pose, self._p("pose_frame"), nominal_frame)
            if converted is not None:
                result.final_pose.header.frame_id = nominal_frame
                result.final_pose.pose.position.x = converted[0]
                result.final_pose.pose.position.y = converted[1]
                qz, qw = _quaternion_from_yaw(converted[2])[2:]
                result.final_pose.pose.orientation.z = qz
                result.final_pose.pose.orientation.w = qw
            nominal = self._pose_stamped_in_frame(
                station.nominal_pose, self._p("pose_frame"))
            if nominal is not None:
                result.anchor_err_pos = float(distance(last_pose, nominal))
                result.anchor_err_yaw = float(
                    abs(angle_diff(nominal[2], last_pose[2])))
        return result

    def _pose_between_frames(self, pose, source, target):
        if source == target:
            return pose
        try:
            tf = self._tf_buffer.lookup_transform(
                target, source, Time(),
                timeout=Duration(seconds=float(self._p("tf_timeout_s"))))
        except TransformException:
            return None
        ty = _yaw_from_quaternion(tf.transform.rotation)
        tx = float(tf.transform.translation.x)
        tyy = float(tf.transform.translation.y)
        c, s = math.cos(ty), math.sin(ty)
        return (tx + c * pose[0] - s * pose[1],
                tyy + s * pose[0] + c * pose[1],
                wrap_angle(pose[2] + ty))

    def _make_result(self, station, success, failure_reason, detail, duration_s):
        result = DockingResult()
        result.header.stamp = _stamp_now(self)
        # final_pose 约定与 nominal_pose 同坐标系；顶层 header 保持一致。
        result.header.frame_id = (station.nominal_pose.header.frame_id
                                  or self._p("pose_frame"))
        result.station_id = int(station.id)
        result.success = bool(success)
        result.failure_reason = int(failure_reason)
        result.duration_s = float(duration_s)
        result.detail = str(detail)
        result.final_pose = PoseStamped()
        result.final_pose.header = result.header
        result.final_pose.pose.orientation.w = 1.0
        result.anchor_err_pos = 0.0
        result.anchor_err_yaw = 0.0
        return result

    # ---------------------------------------------------------------- 发布
    def _publish_cmd(self, vx, vy, wz):
        if not self._is_arm_stowed():
            vx = vy = wz = 0.0
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self._cmd_pub.publish(msg)

    def _publish_zero(self):
        self._publish_cmd(0.0, 0.0, 0.0)

    def _publish_feedback(self, goal_handle, out):
        self._publish_feedback_values(
            goal_handle, out.phase, out.err_pos, out.err_yaw,
            out.elapsed_s, out.detail)

    def _publish_feedback_values(self, goal_handle, phase, err_pos, err_yaw,
                                 elapsed, detail):
        fb = DockToStation.Feedback()
        fb.phase = int(phase)
        fb.err_pos = float(err_pos)
        fb.err_yaw = float(abs(err_yaw))
        fb.elapsed_s = float(elapsed)
        fb.detail = str(detail)
        goal_handle.publish_feedback(fb)

    # ---------------------------------------------------------------- 配置
    def _build_controller(self):
        return DockingController(
            lateral_enabled=bool(self._p("lateral_enabled")),
            max_linear_approach=float(self._p("max_linear_approach")),
            max_linear_fine=float(self._p("max_linear_fine")),
            max_angular=float(self._p("max_angular")),
            max_linear_accel=float(self._p("max_linear_accel")),
            max_angular_accel=float(self._p("max_angular_accel")),
            kp_xy=float(self._p("kp_xy")),
            kp_yaw=float(self._p("kp_yaw")),
            k_distance=float(self._p("k_distance")),
            k_heading=float(self._p("k_heading")),
            pos_deadband=float(self._p("pos_deadband")),
            yaw_deadband=float(self._p("yaw_deadband")),
            turn_threshold=float(self._p("turn_threshold")),
            drive_threshold=float(self._p("drive_threshold")),
            linear_stop_distance=float(self._p("linear_stop_distance")),
            bearing_filter_alpha=float(self._p("bearing_filter_alpha")),
            reverse_enter_angle=float(self._p("reverse_enter_angle")),
            reverse_exit_angle=float(self._p("reverse_exit_angle")),
            reverse_min_distance=float(self._p("reverse_min_distance")),
            stop_hysteresis=float(self._p("stop_hysteresis")),
            stop_confirm_frames=int(self._p("stop_confirm_frames")))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def destroy_node(self):
        try:
            self._publish_zero()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DockingNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _RCLError as exc:
        # 仿真收尾（Ctrl-C / SIGTERM / 外部 shutdown）时上下文可能先失效，
        # spin 会在 wait set 上抛 "context not valid"。这属于正常退出路径，
        # 不能让它把 traceback 打进仿真日志；真正异常仍由下面的 finally 兜底。
        print(f"docking_node spin 退出：{exc}", flush=True)
    finally:
        # Ctrl-C / SIGTERM 时上下文可能已关闭，此处 publish 会抛 RCLError；
        # 退出路径的零速指令只做尽力而为，不能让 traceback 污染运行日志。
        try:
            node._publish_zero()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
