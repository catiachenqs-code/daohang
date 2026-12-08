#!/usr/bin/env python3
"""``targetperception_node``：L2 3D 点云目标感知 ROS 2 节点（薄适配层）。

输入：
- ``cloud_topic`` (``sensor_msgs/PointCloud2``)：D435 或 Helios-16P 点云；
- ``prior_topic`` (``ranger_mini_v3_interfaces/TargetPrior``)：目标类型、粗略位姿与尺寸；
- ``odom_topic`` (``nav_msgs/Odometry``)：里程计，或直接查 ``odom_frame -> base_frame`` TF；
- ``active_station_topic`` (``ranger_mini_v3_interfaces/Station``)：当前停靠站位（可选）。

输出：
- ``target_pose_topic`` (``geometry_msgs/PoseWithCovarianceStamped``)：``odom -> target``；
- ``relative_pose_topic`` (``geometry_msgs/PoseWithCovarianceStamped``)：供 L4 ``docking_node``；
- ``confidence_topic`` (``std_msgs/Float32``) 与 ``locked_topic`` (``std_msgs/Bool``)；
- TF ``odom_frame -> target_frame``（锁定后持续发布）。
"""
from __future__ import annotations

import math
import threading
from collections import deque
from typing import Optional, Tuple

import rclpy
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32
from tf2_ros import (Buffer, TransformBroadcaster, TransformException,
                     TransformListener)

try:  # Humble 下 RCLError 只从 pybind11 模块导出，没有公开别名
    from rclpy._rclpy_pybind11 import RCLError as _RCLError
except Exception:  # pragma: no cover - 老版本 rclpy 没有该导出
    _RCLError = RuntimeError

from ranger_mini_v3_interfaces.msg import (Station, TargetPrior,
                                           TargetSupportPrior)

from .cloud_ops import unpack_pointcloud2_xyz
from .fitting import (TYPE_FLAT, FitParams, SupportPriorSpec, TargetPriorSpec,
                      fit_target, support_speed_ok)
from .se2 import (between_se2, compose_se2, quat_to_yaw,
                  transform_to_matrix44, transform_points_3d, yaw_to_quat)
from .tracker import OdomTargetTracker, TrackerParams

_PARAMS = [
    ("cloud_topic", "/depth/points"),
    ("prior_topic", "/target_prior"),
    ("odom_topic", "/odom"),
    ("active_station_topic", "/docking/active_station"),
    ("target_pose_topic", "/target_perception/target_pose"),
    ("relative_pose_topic", "/docking/relative_pose"),
    ("confidence_topic", "/target_perception/confidence"),
    ("locked_topic", "/target_perception/locked"),
    ("odom_frame", "odom"),
    ("base_frame", "base_link"),
    ("target_frame", "target"),
    ("station_frame", "station"),
    ("publish_tf", True),
    ("publish_prior_tf_until_locked", True),
    ("base_height_m", 0.31),            # 假设值：2D 里程计 odom->base_link z=0 时底盘中心离地高度
    ("publish_hz", 20.0),
    ("tf_timeout_s", 0.10),
    # 用点云消息头时间戳查 TF（而非最新 TF）：旧实现用 Time() 取最新 TF，点云比它
    # 早 0.05~0.09 s（103 帧离线实锤），0.2 m/s 下整帧点云被带偏约 2 cm。
    # 查不到时回退到最新 TF，避免偶发外推异常导致丢帧。
    ("tf_use_msg_stamp", True),
    ("cloud_stride", 2),
    ("stale_perception_s", 0.30),       # 假设值
    # 拟合拒收 / partial 帧的节流日志周期（#14 第 1 项）：M2-2 曾出现"感知零有效
    # 观测且零日志"的盲查，2 s 一条足够定位，又不会在拒收循环里刷爆日志。
    ("reject_log_throttle_s", 2.0),
    # 拟合参数（均为假设值）
    ("roi_margin_m", 0.65),
    ("denoise_cell_m", 0.02),
    ("denoise_min_pts", 3),
    ("ransac_thresh_m", 0.025),
    ("ransac_iters", 200),
    ("min_inliers", 15),
    ("size_tol_ratio", 0.25),
    ("flat_size_tol_ratio", 0.12),
    ("flat_surface_layer_enable", False),
    ("flat_surface_layer_below_m", 0.005),
    ("flat_surface_layer_above_m", 0.030),
    ("flat_surface_layer_min_points", 12),
    # 支撑竖直面反推中心（方案 A）：任务侧通过可选 latched 话题声明支撑外廓时启用；
    # 未声明支撑的任务完全走原有拟合路径。
    ("support_prior_topic", "/target_support_prior"),
    ("support_path_enable", True),
    ("support_min_support_pts", 20),
    ("support_min_face_pts", 8),
    ("support_face_tol_m", 0.03),
    ("support_bin_m", 0.02),
    ("support_peak_sharp", 0.60),
    ("support_min_face_zspan_m", 0.02),
    ("support_normal_radius_m", 0.06),
    ("support_near_window_m", 1.20),
    ("support_c_range_m", 0.90),
    ("support_roi_extra_m", 0.36),
    ("support_min_yaw_margin", 1.15),
    ("support_low_speed_v", 0.05),
    ("support_low_speed_w", 0.10),
    ("support_confidence", 0.80),
    ("support_consistency_check_enable", False),
    ("support_consistency_warn_m", 0.30),
    ("support_lock_hold_gate_m", 0.05),
    ("min_visible_ratio", 0.40),
    ("partial_span_ratio", 0.88),
    ("max_thickness_margin_m", 0.10),
    ("max_segment_gap_m", 0.28),
    ("edge_band_m", 0.03),
    # 竖放多候选剥离与先验门限（假设值）：防止稀疏点云误锁背景墙
    ("prior_gate_normal_m", 0.45),
    ("prior_gate_center_m", 0.70),
    ("max_line_candidates", 6),
    # 点云滑动窗口累积（假设值）：低分辨率相机单帧点数不足时，仅在单帧拟合
    # 失败后用累积帧重试，因此点数上限要压住，避免失败路径拖垮实时率。
    ("cloud_accum_window_s", 1.0),
    ("cloud_accum_max_points", 24000),
    ("base_sigma_xy_m", 0.015),
    ("base_sigma_yaw_rad", 0.015),
    # 锁定跟踪参数（均为假设值）
    ("lock_confirm_frames", 2),
    ("min_lock_confidence", 0.35),
    ("lock_consistency_m", 0.05),
    ("lock_consistency_yaw_rad", 0.10),
    ("require_full_frame_for_lock", True),
    ("lock_hold_gate_m", 0.08),
    ("lock_hold_gate_yaw_rad", 0.15),
    ("drift_confirm_frames", 12),
    ("smooth_alpha", 0.35),
    ("update_gate_m", 0.25),
    ("update_gate_yaw", 0.35),
    ("odom_drift_xy_per_m", 0.02),
    ("odom_drift_yaw_per_m", 0.02),
    ("odom_drift_yaw_per_rad", 0.03),
    ("max_var_xy", 0.09),
    ("max_var_yaw", 0.09),
]


def _cov36(var_xy: float, var_yaw: float) -> list:
    cov = [0.0] * 36
    cov[0] = float(var_xy)
    cov[7] = float(var_xy)
    cov[14] = 1.0
    cov[21] = 1.0
    cov[28] = 1.0
    cov[35] = float(var_yaw)
    return cov


class TargetPerceptionNode(Node):
    """L2 点云目标感知与里程计锁定节点。"""

    def __init__(self):
        super().__init__("targetperception_node")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        for name, default in _PARAMS:
            self.declare_parameter(name, default)

        self._fit_params = FitParams(
            roi_margin_m=float(self._p("roi_margin_m")),
            denoise_cell_m=float(self._p("denoise_cell_m")),
            denoise_min_pts=int(self._p("denoise_min_pts")),
            ransac_thresh_m=float(self._p("ransac_thresh_m")),
            ransac_iters=int(self._p("ransac_iters")),
            min_inliers=int(self._p("min_inliers")),
            size_tol_ratio=float(self._p("size_tol_ratio")),
            flat_size_tol_ratio=float(self._p("flat_size_tol_ratio")),
            flat_surface_layer_enable=bool(self._p("flat_surface_layer_enable")),
            flat_surface_layer_below_m=float(self._p("flat_surface_layer_below_m")),
            flat_surface_layer_above_m=float(self._p("flat_surface_layer_above_m")),
            flat_surface_layer_min_points=int(self._p("flat_surface_layer_min_points")),
            support_path_enable=bool(self._p("support_path_enable")),
            support_min_support_pts=int(self._p("support_min_support_pts")),
            support_min_face_pts=int(self._p("support_min_face_pts")),
            support_face_tol_m=float(self._p("support_face_tol_m")),
            support_bin_m=float(self._p("support_bin_m")),
            support_peak_sharp=float(self._p("support_peak_sharp")),
            support_min_face_zspan_m=float(self._p("support_min_face_zspan_m")),
            support_normal_radius_m=float(self._p("support_normal_radius_m")),
            support_near_window_m=float(self._p("support_near_window_m")),
            support_c_range_m=float(self._p("support_c_range_m")),
            support_roi_extra_m=float(self._p("support_roi_extra_m")),
            support_min_yaw_margin=float(self._p("support_min_yaw_margin")),
            support_low_speed_v=float(self._p("support_low_speed_v")),
            support_low_speed_w=float(self._p("support_low_speed_w")),
            support_confidence=float(self._p("support_confidence")),
            support_consistency_check_enable=bool(
                self._p("support_consistency_check_enable")),
            support_consistency_warn_m=float(self._p("support_consistency_warn_m")),
            min_visible_ratio=float(self._p("min_visible_ratio")),
            partial_span_ratio=float(self._p("partial_span_ratio")),
            max_thickness_margin_m=float(self._p("max_thickness_margin_m")),
            max_segment_gap_m=float(self._p("max_segment_gap_m")),
            edge_band_m=float(self._p("edge_band_m")),
            prior_gate_normal_m=float(self._p("prior_gate_normal_m")),
            prior_gate_center_m=float(self._p("prior_gate_center_m")),
            max_line_candidates=int(self._p("max_line_candidates")),
            base_sigma_xy_m=float(self._p("base_sigma_xy_m")),
            base_sigma_yaw_rad=float(self._p("base_sigma_yaw_rad")),
        )
        self._tracker_params = TrackerParams(
            lock_confirm_frames=int(self._p("lock_confirm_frames")),
            min_lock_confidence=float(self._p("min_lock_confidence")),
            smooth_alpha=float(self._p("smooth_alpha")),
            update_gate_m=float(self._p("update_gate_m")),
            update_gate_yaw=float(self._p("update_gate_yaw")),
            odom_drift_xy_per_m=float(self._p("odom_drift_xy_per_m")),
            odom_drift_yaw_per_m=float(self._p("odom_drift_yaw_per_m")),
            odom_drift_yaw_per_rad=float(self._p("odom_drift_yaw_per_rad")),
            max_var_xy=float(self._p("max_var_xy")),
            max_var_yaw=float(self._p("max_var_yaw")),
            lock_consistency_m=float(self._p("lock_consistency_m")),
            lock_consistency_yaw_rad=float(self._p("lock_consistency_yaw_rad")),
            require_full_frame_for_lock=bool(self._p("require_full_frame_for_lock")),
            lock_hold_gate_m=float(self._p("lock_hold_gate_m")),
            lock_hold_gate_yaw_rad=float(self._p("lock_hold_gate_yaw_rad")),
            drift_confirm_frames=int(self._p("drift_confirm_frames")),
        )
        self._tracker = OdomTargetTracker(self._tracker_params)
        self._lock_logged = False
        self._last_reject_reason = ""
        self._lock = threading.Lock()
        # 支撑外廓先验（可选 latched 话题）与当前底盘速度（低速门控用）
        self._support: Optional[SupportPriorSpec] = None
        self._support_target_id: str = ""
        self._speed: Tuple[float, float] = (0.0, 0.0)
        # 1 s 滑动窗口点云缓冲：odom 系下世界静止，可安全累积多帧提升点密度
        self._cloud_buf = deque()
        self._cloud_lock = threading.Lock()
        self._prior: Optional[Tuple[str, TargetPriorSpec]] = None
        self._prior_id: str = ""
        self._station_in_target: Optional[Tuple[float, float, float]] = None

        self._cb_group = ReentrantCallbackGroup()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            TargetPrior, self._p("prior_topic"),
            self._on_prior, latched_qos, callback_group=self._cb_group,
        )
        self.create_subscription(
            TargetSupportPrior, self._p("support_prior_topic"),
            self._on_support_prior, latched_qos, callback_group=self._cb_group,
        )
        self.create_subscription(
            Station, self._p("active_station_topic"),
            self._on_active_station, latched_qos, callback_group=self._cb_group,
        )
        self.create_subscription(
            Odometry, self._p("odom_topic"),
            self._on_odom, 20, callback_group=self._cb_group,
        )
        self.create_subscription(
            PointCloud2, self._p("cloud_topic"),
            self._on_cloud, qos_profile_sensor_data, callback_group=self._cb_group,
        )

        self._target_pub = self.create_publisher(
            PoseWithCovarianceStamped, self._p("target_pose_topic"), 10)
        self._rel_pub = self.create_publisher(
            PoseWithCovarianceStamped, self._p("relative_pose_topic"), 10)
        self._conf_pub = self.create_publisher(
            Float32, self._p("confidence_topic"), 10)
        self._locked_pub = self.create_publisher(
            Bool, self._p("locked_topic"), 10)

        hz = max(1.0, float(self._p("publish_hz")))
        self._timer = self.create_timer(
            1.0 / hz, self._on_timer, callback_group=self._cb_group)
        self.get_logger().info(
            f"targetperception_node 就绪：cloud={self._p('cloud_topic')} "
            f"prior={self._p('prior_topic')} rel={self._p('relative_pose_topic')}"
        )

    def _p(self, name: str):
        return self.get_parameter(name).value

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _lookup_se2(self, target_frame: str,
                    source_frame: str) -> Optional[Tuple[float, float, float]]:
        if target_frame == source_frame:
            return (0.0, 0.0, 0.0)
        try:
            tf = self._tf_buffer.lookup_transform(
                target_frame, source_frame, Time(),
                timeout=Duration(seconds=float(self._p("tf_timeout_s"))))
            q = tf.transform.rotation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            return (float(tf.transform.translation.x),
                    float(tf.transform.translation.y),
                    yaw)
        except (TransformException, ValueError):
            return None

    def _lookup_mat44(self, target_frame: str,
                      source_frame: str,
                      stamp: Optional[Time] = None):
        """查 ``target_frame -> source_frame`` 的 4x4 变换。

        ``stamp`` 非 None 时先按该时刻查（点云时间戳对齐），失败再回退到最新 TF，
        保证偶发外推异常不会让整帧点云被丢弃。
        """
        if target_frame == source_frame:
            return transform_to_matrix44(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)
        queries = [stamp, Time()] if stamp is not None else [Time()]
        for query in queries:
            try:
                tf = self._tf_buffer.lookup_transform(
                    target_frame, source_frame, query,
                    timeout=Duration(seconds=float(self._p("tf_timeout_s"))))
            except (TransformException, ValueError):
                continue
            t = tf.transform.translation
            q = tf.transform.rotation
            if stamp is not None and query is not stamp:
                self.get_logger().warn(
                    "按点云时间戳查 TF 失败，已回退到最新 TF", throttle_duration_sec=5.0)
            return transform_to_matrix44(t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        return None

    def _on_prior(self, msg: TargetPrior):
        try:
            q = msg.rough_pose.orientation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
        except ValueError:
            self.get_logger().warn("TargetPrior 四元数非法，忽略")
            return
        spec = TargetPriorSpec(
            target_type=int(msg.target_type),
            rough_x=float(msg.rough_pose.position.x),
            rough_y=float(msg.rough_pose.position.y),
            rough_yaw=yaw,
            size_x=float(msg.size.x),
            size_y=float(msg.size.y),
            size_z=float(msg.size.z),
            z_min=float(msg.z_min),
            z_max=float(msg.z_max),
        )
        frame = (msg.header.frame_id or self._p("odom_frame")).strip()
        with self._lock:
            if msg.target_id and msg.target_id != self._prior_id:
                self._tracker.reset()
                self._lock_logged = False
                self._station_in_target = None
                self._prior_id = msg.target_id
                # 换了目标就丢掉上一目标的累积点云，避免短时串帧
                self._reset_cloud_buffer()
                # 跨目标切换时清掉属于旧目标的支撑先验，避免新目标静默继承
                if (self._support is not None
                        and self._support_target_id
                        and self._support_target_id != msg.target_id):
                    self._support = None
                    self._support_target_id = ""
                    self._rebuild_tracker(False)
            self._prior = (frame, spec)
        self.get_logger().info(
            f"收到 TargetPrior id={msg.target_id} type={spec.target_type} "
            f"frame={frame} size=({spec.size_x:.2f},{spec.size_y:.2f})"
        )

    def _rebuild_tracker(self, support_active: bool):
        """按是否走支撑路径重建 tracker：支撑路径用更紧的锁后门限。

        支撑反推观测本身很稳（103 帧离线锁定误差 0.004 m），锁后只允许低速且通过
        紧门限的帧微调，避免被近距坏帧拖走（#10 实测末帧锁点会被拖到 0.068 m）。
        """
        base = self._tracker_params
        if support_active:
            gate = min(float(base.lock_hold_gate_m),
                       float(self._p("support_lock_hold_gate_m")))
            params = TrackerParams(
                lock_confirm_frames=base.lock_confirm_frames,
                min_lock_confidence=base.min_lock_confidence,
                smooth_alpha=base.smooth_alpha,
                update_gate_m=base.update_gate_m,
                update_gate_yaw=base.update_gate_yaw,
                odom_drift_xy_per_m=base.odom_drift_xy_per_m,
                odom_drift_yaw_per_m=base.odom_drift_yaw_per_m,
                odom_drift_yaw_per_rad=base.odom_drift_yaw_per_rad,
                max_var_xy=base.max_var_xy,
                max_var_yaw=base.max_var_yaw,
                lock_consistency_m=base.lock_consistency_m,
                lock_consistency_yaw_rad=base.lock_consistency_yaw_rad,
                require_full_frame_for_lock=base.require_full_frame_for_lock,
                lock_hold_gate_m=gate,
                lock_hold_gate_yaw_rad=base.lock_hold_gate_yaw_rad,
                drift_confirm_frames=base.drift_confirm_frames,
            )
        else:
            params = base
        old_odom = getattr(self._tracker, "_odom_pose", None)
        old_stamp = getattr(self._tracker, "_last_odom_stamp", None)
        self._tracker = OdomTargetTracker(params)
        if old_odom is not None:
            # 重建不能丢已缓存的里程计位姿，否则锁后预测会跳变
            self._tracker.update_odom(
                old_stamp if old_stamp is not None else self._now_s(), old_odom)
        self._lock_logged = False

    def _on_support_prior(self, msg: TargetSupportPrior):
        """接收可选的支撑结构外廓先验（latched）。

        ``enabled=False`` 或未收到该话题时，感知侧 100% 走原有拟合路径。
        """
        support_tid = str(msg.target_id or "").strip()
        with self._lock:
            if support_tid and self._prior_id and support_tid != self._prior_id:
                self.get_logger().warn(
                    "忽略不匹配的 TargetSupportPrior id=%s（当前目标=%s）"
                    % (support_tid, self._prior_id))
                return
        if not bool(msg.enabled):
            with self._lock:
                if self._support is not None:
                    self._support = None
                    self._support_target_id = ""
                    self._rebuild_tracker(False)
            self.get_logger().info("TargetSupportPrior enabled=false，支撑路径关闭")
            return
        outer_x = float(msg.outer_half_x)
        outer_y = float(msg.outer_half_y)
        inner_x = float(msg.inner_half_x)
        inner_y = float(msg.inner_half_y)
        if outer_x <= 0.0 or outer_y <= 0.0:
            self.get_logger().warn("TargetSupportPrior 外框半尺寸必须为正，忽略")
            return
        if inner_x < 0.0 or inner_y < 0.0 or inner_x >= outer_x or inner_y >= outer_y:
            self.get_logger().warn(
                "TargetSupportPrior 内框半尺寸必须满足 0 <= inner < outer，忽略")
            return
        spec = SupportPriorSpec(outer_half_x=outer_x, outer_half_y=outer_y,
                                inner_half_x=inner_x, inner_half_y=inner_y)
        with self._lock:
            changed = (self._support != spec
                       or self._support_target_id != support_tid)
            self._support = spec
            self._support_target_id = support_tid
            if changed:
                self._rebuild_tracker(True)
        self.get_logger().info(
            f"收到 TargetSupportPrior id={msg.target_id} "
            f"outer=({outer_x:.2f},{outer_y:.2f}) inner=({inner_x:.2f},{inner_y:.2f})"
        )

    def _on_active_station(self, msg: Station):
        try:
            q = msg.nominal_pose.pose.orientation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            pose = (
                float(msg.nominal_pose.pose.position.x),
                float(msg.nominal_pose.pose.position.y),
                yaw,
            )
        except ValueError:
            return
        frame = (msg.nominal_pose.header.frame_id or self._p("target_frame")).strip()
        with self._lock:
            target_frame = self._p("target_frame")
            if frame == target_frame or frame == "":
                self._station_in_target = pose
            elif self._tracker.target_in_odom is not None:
                tf_odom_frame = self._lookup_se2(self._p("odom_frame"), frame)
                if tf_odom_frame is not None:
                    station_odom = compose_se2(tf_odom_frame, pose)
                    self._station_in_target = between_se2(
                        self._tracker.target_in_odom, station_odom)

    def _on_odom(self, msg: Odometry):
        try:
            q = msg.pose.pose.orientation
            yaw = quat_to_yaw(q.x, q.y, q.z, q.w)
            pose = (
                float(msg.pose.pose.position.x),
                float(msg.pose.pose.position.y),
                yaw,
            )
        except ValueError:
            return
        with self._lock:
            self._speed = (
                math.hypot(float(msg.twist.twist.linear.x),
                           float(msg.twist.twist.linear.y)),
                abs(float(msg.twist.twist.angular.z)),
            )
            self._tracker.update_odom(self._now_s(), pose)

    def _prior_in_odom(self, frame: str, spec: TargetPriorSpec) -> Optional[TargetPriorSpec]:
        odom_frame = self._p("odom_frame")
        if frame == odom_frame:
            return spec
        tf = self._lookup_se2(odom_frame, frame)
        if tf is None:
            return None
        rx, ry, ryaw = compose_se2(tf, (spec.rough_x, spec.rough_y, spec.rough_yaw))
        return TargetPriorSpec(
            target_type=spec.target_type,
            rough_x=rx,
            rough_y=ry,
            rough_yaw=ryaw,
            size_x=spec.size_x,
            size_y=spec.size_y,
            size_z=spec.size_z,
            z_min=spec.z_min,
            z_max=spec.z_max,
        )

    def _push_cloud_frame(self, stamp_s: float, pts_odom: np.ndarray) -> None:
        """把当前帧压入 1 s 滑动窗口（odom 系世界静止，可直接累积）。"""
        window = float(self._p("cloud_accum_window_s"))
        if window <= 0.0:
            return
        max_pts = max(1, int(self._p("cloud_accum_max_points")))
        with self._cloud_lock:
            self._cloud_buf.append((stamp_s, pts_odom))
            horizon = stamp_s - window
            while self._cloud_buf and self._cloud_buf[0][0] < horizon:
                self._cloud_buf.popleft()
            total = sum(frame.shape[0] for _, frame in self._cloud_buf)
            while len(self._cloud_buf) > 1 and total > max_pts:
                total -= self._cloud_buf.popleft()[1].shape[0]

    def _accumulated_cloud(self) -> Optional[np.ndarray]:
        """返回窗口内多帧拼接的点云；不足两帧返回 None（无需重试）。"""
        with self._cloud_lock:
            if len(self._cloud_buf) < 2:
                return None
            frames = [frame for _, frame in self._cloud_buf]
        return np.vstack(frames)

    def _reset_cloud_buffer(self) -> None:
        with self._cloud_lock:
            self._cloud_buf.clear()

    def _reject_throttle_s(self) -> float:
        return max(0.1, float(self._p("reject_log_throttle_s")))

    def _log_fit_outcome(self, fit, prior_odom) -> None:
        """拟合拒收 / partial 帧的节流日志（#14 第 1 项，纯日志不参与判定）。

        M2-2 曾出现"感知零有效观测且零日志"的盲查：既看不到拒收原因，也看不到
        可见尺寸。这里把最近一次拒收原因与可见尺寸按 ``reject_log_throttle_s``
        打出来；``fit.ok`` 但 ``partial`` 且开启完整帧门时也提示"会被拒锁"，
        避免把"锁定门饿死"误判成"拟合失败"。
        """
        if not fit.ok:
            self._last_reject_reason = str(fit.reason)
            self.get_logger().warn(
                "拟合拒收: %s | 可见点数=%d 先验尺寸=(%.2f,%.2f) 高度带=[%.2f,%.2f]"
                % (fit.reason, int(fit.n_inliers), prior_odom.size_x,
                   prior_odom.size_y, prior_odom.z_min, prior_odom.z_max),
                throttle_duration_sec=self._reject_throttle_s())
            return
        if fit.partial and bool(self._p("require_full_frame_for_lock")):
            ratio = float(self._p("partial_span_ratio"))
            self.get_logger().warn(
                "拟合 ok 但为 partial 帧，require_full_frame_for_lock=true 会拒锁: "
                "span=(%.3f,%.3f) 需 >= (%.3f,%.3f)"
                % (fit.span_x, fit.span_y, prior_odom.size_x * ratio,
                   prior_odom.size_y * ratio),
                throttle_duration_sec=self._reject_throttle_s())

    def _on_cloud(self, msg: PointCloud2):
        with self._lock:
            prior_entry = self._prior
            support = self._support
            speed = self._speed
        if prior_entry is None:
            self.get_logger().warn(
                "尚未收到 TargetPrior，丢弃点云帧",
                throttle_duration_sec=self._reject_throttle_s())
            return
        prior_frame, prior_spec = prior_entry
        prior_odom = self._prior_in_odom(prior_frame, prior_spec)
        if prior_odom is None:
            self.get_logger().warn(
                "先验无法变换到 %s 系（frame=%s），丢弃点云帧"
                % (self._p("odom_frame"), prior_frame),
                throttle_duration_sec=self._reject_throttle_s())
            return

        use_support = (
            support is not None
            and bool(self._p("support_path_enable"))
            and int(prior_odom.target_type) == TYPE_FLAT
        )
        if use_support and not support_speed_ok(speed[0], speed[1], self._fit_params):
            # 低速门控必须拦在解包与 _push_cloud_frame() 之前：否则停稳后的首帧
            # 一旦回退 _accumulated_cloud()，1 s 滑窗里会混入停稳前的高速运动帧，
            # 等于绕过门控（#11 第一段实测运动帧把锁定误差从 0.004 拖到 0.097 m）。
            self.get_logger().info(
                "支撑路径低速门控拒收本帧: v=%.3f w=%.3f" % (speed[0], speed[1]),
                throttle_duration_sec=self._reject_throttle_s())
            return

        odom_frame = self._p("odom_frame")
        cloud_frame = (msg.header.frame_id or odom_frame).strip()
        stamp_s = float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec)
        query_time: Optional[Time] = None
        if bool(self._p("tf_use_msg_stamp")) and stamp_s > 0.0:
            query_time = Time(seconds=int(msg.header.stamp.sec),
                              nanoseconds=int(msg.header.stamp.nanosec))
        mat = self._lookup_mat44(odom_frame, cloud_frame, query_time)
        if mat is None:
            self.get_logger().warn(
                "查不到 %s -> %s 的 TF，丢弃点云帧" % (odom_frame, cloud_frame),
                throttle_duration_sec=self._reject_throttle_s())
            return

        try:
            pts = unpack_pointcloud2_xyz(msg, stride_step=int(self._p("cloud_stride")))
        except ValueError as exc:
            self.get_logger().warn(f"点云解包失败: {exc}")
            return
        if pts.shape[0] == 0:
            self.get_logger().warn(
                "点云为空，丢弃本帧",
                throttle_duration_sec=self._reject_throttle_s())
            return

        pts_odom = transform_points_3d(pts, mat)
        if cloud_frame != odom_frame:
            base_mat = self._lookup_mat44(odom_frame, self._p("base_frame"), query_time)
            if base_mat is not None and abs(float(base_mat[2, 3])) < 0.05:
                pts_odom = pts_odom.copy()
                pts_odom[:, 2] += float(self._p("base_height_m"))
        if stamp_s <= 0.0:
            stamp_s = self._now_s()
        self._push_cloud_frame(stamp_s, pts_odom)
        sensor_xy = (float(mat[0, 3]), float(mat[1, 3]))

        if use_support:
            fit = fit_target(pts_odom, prior_odom, self._fit_params,
                             sensor_xy=sensor_xy, support=support)
            if not fit.ok:
                accumulated = self._accumulated_cloud()
                if accumulated is not None:
                    fit_acc = fit_target(accumulated, prior_odom, self._fit_params,
                                         sensor_xy=sensor_xy, support=support)
                    if fit_acc.ok:
                        fit = fit_acc
            if fit.ok and bool(self._p("support_consistency_check_enable")):
                # 表面拟合仅作一致性告警校验，不参与定位（默认关闭，避免额外 CPU）。
                surf = fit_target(pts_odom, prior_odom, self._fit_params,
                                  sensor_xy=sensor_xy)
                if surf.ok:
                    diff = math.hypot(surf.x - fit.x, surf.y - fit.y)
                    if diff > float(self._p("support_consistency_warn_m")):
                        self.get_logger().warn(
                            "支撑反推与表面拟合不一致: %.3f m" % diff,
                            throttle_duration_sec=5.0)
        else:
            fit = fit_target(pts_odom, prior_odom, self._fit_params, sensor_xy=sensor_xy)
            if not fit.ok:
                # 单帧稀疏导致拟合失败时，用 1 s 窗口累积帧重试一次：只在失败路径
                # 付这份 CPU 代价，正常帧仍走单帧（RTF 已受 CPU 限制）。
                accumulated = self._accumulated_cloud()
                if accumulated is not None:
                    fit_acc = fit_target(
                        accumulated, prior_odom, self._fit_params, sensor_xy=sensor_xy)
                    if fit_acc.ok:
                        fit = fit_acc

        self._log_fit_outcome(fit, prior_odom)
        odom_pose = self._lookup_se2(odom_frame, self._p("base_frame"))
        now_s = self._now_s()
        with self._lock:
            self._tracker.update_perception(now_s, fit, odom_pose=odom_pose)

    def _on_timer(self):
        odom_frame = self._p("odom_frame")
        base_frame = self._p("base_frame")
        odom_tf = self._lookup_se2(odom_frame, base_frame)
        now_s = self._now_s()
        with self._lock:
            if odom_tf is not None:
                self._tracker.update_odom(now_s, odom_tf)
            est = self._tracker.predict_relative_pose(
                now_s,
                station_in_target=self._station_in_target,
                stale_perception_s=float(self._p("stale_perception_s")),
            )
            locked_now = bool(est is not None and est.locked)
            lock_info = None
            if locked_now and not self._lock_logged:
                self._lock_logged = True
                lock_info = self._tracker.lock_frame_info

        self._locked_pub.publish(Bool(data=locked_now))
        if lock_info is not None:
            partial, sx, sy = lock_info
            self.get_logger().info(
                "目标锁定：被锁帧 partial=%s span=(%.2f, %.2f) m"
                % (partial, sx, sy))
        if est is None or not est.valid:
            self._conf_pub.publish(Float32(data=0.0))
            if bool(self._p("publish_tf")) and bool(self._p("publish_prior_tf_until_locked")):
                with self._lock:
                    prior_entry = self._prior
                if prior_entry is not None:
                    prior_odom = self._prior_in_odom(prior_entry[0], prior_entry[1])
                    if prior_odom is not None:
                        _, _, pqz, pqw = yaw_to_quat(prior_odom.rough_yaw)
                        tf_msg = TransformStamped()
                        tf_msg.header.stamp = self.get_clock().now().to_msg()
                        tf_msg.header.frame_id = odom_frame
                        tf_msg.child_frame_id = self._p("target_frame")
                        tf_msg.transform.translation.x = float(prior_odom.rough_x)
                        tf_msg.transform.translation.y = float(prior_odom.rough_y)
                        tf_msg.transform.translation.z = 0.0
                        tf_msg.transform.rotation.z = pqz
                        tf_msg.transform.rotation.w = pqw
                        self._tf_broadcaster.sendTransform(tf_msg)
            return

        self._conf_pub.publish(Float32(data=float(est.confidence)))
        stamp = self.get_clock().now().to_msg()

        # 1) odom -> target PoseWithCovarianceStamped
        t_msg = PoseWithCovarianceStamped()
        t_msg.header.stamp = stamp
        t_msg.header.frame_id = odom_frame
        t_msg.pose.pose.position.x = est.target_in_odom[0]
        t_msg.pose.pose.position.y = est.target_in_odom[1]
        t_msg.pose.pose.position.z = 0.0
        _, _, qz, qw = yaw_to_quat(est.target_in_odom[2])
        t_msg.pose.pose.orientation.z = qz
        t_msg.pose.pose.orientation.w = qw
        t_msg.pose.covariance = _cov36(est.var_xy, est.var_yaw)
        self._target_pub.publish(t_msg)

        # 2) base_link 在站位系或目标系下的相对位姿 -> docking_node
        r_msg = PoseWithCovarianceStamped()
        r_msg.header.stamp = stamp
        r_msg.header.frame_id = (
            self._p("station_frame") if est.frame_id == "station"
            else self._p("target_frame")
        )
        r_msg.pose.pose.position.x = est.pose_in_frame[0]
        r_msg.pose.pose.position.y = est.pose_in_frame[1]
        r_msg.pose.pose.position.z = 0.0
        _, _, rqz, rqw = yaw_to_quat(est.pose_in_frame[2])
        r_msg.pose.pose.orientation.z = rqz
        r_msg.pose.pose.orientation.w = rqw
        r_msg.pose.covariance = _cov36(est.var_xy, est.var_yaw)
        self._rel_pub.publish(r_msg)

        # 3) TF: odom -> target
        if bool(self._p("publish_tf")):
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = odom_frame
            tf_msg.child_frame_id = self._p("target_frame")
            tf_msg.transform.translation.x = est.target_in_odom[0]
            tf_msg.transform.translation.y = est.target_in_odom[1]
            tf_msg.transform.translation.z = 0.0
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TargetPerceptionNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _RCLError as exc:
        # 仿真收尾时上下文先失效，spin 会在 wait set 上抛 "context not valid"；
        # 属正常退出路径，不写 traceback。
        print(f"targetperception_node spin 退出：{exc}", flush=True)
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
