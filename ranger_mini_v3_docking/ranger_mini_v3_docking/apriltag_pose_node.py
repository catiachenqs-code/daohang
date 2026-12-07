#!/usr/bin/env python3
"""``apriltag_pose_node``：把 AprilTag 检测转成 docking 的相对位姿输入。

订阅 ``apriltag_ros`` 的检测数组，挑出目标标签，用 ``tag_geometry`` 的几何
链条算出 base_link 在**站位坐标系**下的位姿，发布
``geometry_msgs/PoseWithCovarianceStamped``，直接接到 ``docking_node`` 的
``relative_pose_topic``。

- 没有检测、检测的 ``decision_margin`` 低于阈值、或几何反解失败时**不发布**
  （对接器会按"相对源无效"退回 TF，而不是拿到一个假位姿）；
- 标签尺寸 / 族 / 贴装位姿 / 相机外参全部是 yaml 参数，未标定前都是假设值；
- 单标签精度不足 5 cm 容差（见 ``apriltag_pose`` 模块说明），本节点不改变
  这一点，只负责把链路做通。

消息类型：``apriltag_msgs/msg/AprilTagDetectionArray``（ROS 2 的
``apriltag_ros`` 发行版）。若环境里是 ``apriltag_ros/msg`` 的同名消息，
下面的导入回退会自动尝试；两者都缺时节点启动即报错并说明缺什么。
"""
import math

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from .apriltag_pose import (TagDetection, TagPoseEstimator,
                            default_tag_frame, transform_from_xyz_rpy)

try:  # ROS 2 apriltag_ros（christianrauch）导出的消息包
    from apriltag_msgs.msg import AprilTagDetectionArray  # type: ignore
except ImportError:  # pragma: no cover - 取决于环境
    try:
        from apriltag_ros.msg import AprilTagDetectionArray  # type: ignore
    except ImportError:
        AprilTagDetectionArray = None

_PARAMS = [
    ("detections_topic", "/apriltag/detections"),
    ("relative_pose_topic", "/docking/relative_pose"),
    ("station_frame", "station"),
    ("camera_frame", ""),          # 空 = 使用检测消息的 header.frame_id
    ("tag_frame", ""),             # 空 = 使用 apriltag_ros 默认名 tag<family>:<id>
    ("tf_timeout_s", 0.05),        # 从 TF 读取 T_cam_tag 的等待上限
    ("tag_id", 0),                 # <0 = 接受任意标签
    ("tag_size_m", 0.10),          # 假设值：标签外边长，待确认（阻塞项 5）
    ("tag_family", "tag36h11"),    # 假设值
    ("min_decision_margin", 30.0),  # 假设值
    # 相机在 base_link 下的外参（假设值，待标定）
    ("cam_x", 0.25),
    ("cam_y", 0.0),
    ("cam_z", 0.30),
    ("cam_roll", 0.0),
    ("cam_pitch", 0.0),
    ("cam_yaw", 0.0),
    # 标签在站位坐标系下的贴装位姿（假设值，待标定）
    ("tag_x", 0.0),
    ("tag_y", 0.0),
    ("tag_z", 0.0),
    ("tag_roll", 0.0),
    ("tag_pitch", 0.0),
    ("tag_yaw", 0.0),
    # 观测方差先验（假设值，0.02 m / 0.02 rad）
    ("default_var_xy", 0.0004),
    ("default_var_yaw", 0.0004),
]


def _quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class AprilTagPoseNode(Node):
    """检测 -> 站位系相对位姿的薄适配节点。"""

    def __init__(self):
        super().__init__("apriltag_pose_node")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        for name, default in _PARAMS:
            self.declare_parameter(name, default)

        if AprilTagDetectionArray is None:
            raise RuntimeError(
                "找不到 apriltag 检测消息类型：需要 apriltag_msgs"
                "（或 apriltag_ros.msg）中的 AprilTagDetectionArray。"
                "请确认已安装 apriltag_ros 并 source 对应工作空间。")

        self._estimator = TagPoseEstimator(
            transform_from_xyz_rpy(
                self._p("cam_x"), self._p("cam_y"), self._p("cam_z"),
                self._p("cam_roll"), self._p("cam_pitch"), self._p("cam_yaw")),
            transform_from_xyz_rpy(
                self._p("tag_x"), self._p("tag_y"), self._p("tag_z"),
                self._p("tag_roll"), self._p("tag_pitch"), self._p("tag_yaw")),
            tag_id=int(self._p("tag_id")),
            min_decision_margin=float(self._p("min_decision_margin")),
            default_var_xy=float(self._p("default_var_xy")),
            default_var_yaw=float(self._p("default_var_yaw")))

        self._cb_group = ReentrantCallbackGroup()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._pub = self.create_publisher(
            PoseWithCovarianceStamped, self._p("relative_pose_topic"), 10)
        self._sub = self.create_subscription(
            AprilTagDetectionArray, self._p("detections_topic"),
            self._on_detections, 10, callback_group=self._cb_group)

        self._published = 0
        self._empty = 0
        self._rejected = 0
        self._tf_missed = 0
        self.get_logger().info(
            "apriltag_pose_node 就绪：%s -> %s，tag_id=%s size=%.3f m "
            "family=%s"
            % (self._p("detections_topic"), self._p("relative_pose_topic"),
               self._p("tag_id"), float(self._p("tag_size_m")),
               self._p("tag_family")))

    def _p(self, name):
        return self.get_parameter(name).value

    def _on_detections(self, msg):
        raw = list(msg.detections or [])
        if not raw:
            self._empty += 1
            return
        target_id = int(self._p("tag_id"))
        min_margin = float(self._p("min_decision_margin"))
        candidates = [
            d for d in raw
            if (target_id < 0 or int(d.id) == target_id)
            and float(getattr(d, "decision_margin", 0.0)) >= min_margin
        ]
        if not candidates:
            self._rejected += 1
            if self._rejected == 1:
                self.get_logger().warn(
                    "收到检测但没有可用目标标签（id 不匹配或 decision_margin "
                    "低于 %.1f），不发布位姿" % min_margin)
            return

        candidates.sort(
            key=lambda d: float(getattr(d, "decision_margin", 0.0)),
            reverse=True)
        detections = []
        for d in candidates:
            plain = self._to_plain(d, msg.header)
            if plain is not None:
                detections.append(plain)
                break
        if not detections:
            self._tf_missed += 1
            if self._tf_missed == 1:
                self.get_logger().warn(
                    "检测到标签但未查到对应 TF（camera_frame->tag_frame），"
                    "不发布位姿")
            return

        result = self._estimator.estimate(detections)
        if result is None:
            self._rejected += 1
            return
        pose, var_xy, var_yaw = result
        self._publish(pose, var_xy, var_yaw, msg)
        self._published += 1
        if self._published == 1:
            self.get_logger().info(
                "首帧相对位姿：x=%.3f y=%.3f yaw=%.3f（站位系）"
                % (pose[0], pose[1], pose[2]))

    def _to_plain(self, detection, header):
        """ROS 检测消息（或伴随 TF）-> :class:`TagDetection`（纯数据）。"""
        margin = float(getattr(detection, "decision_margin", 0.0))
        tag_id = int(detection.id)
        if hasattr(detection, "pose"):
            pose = detection.pose
            covariance = ()
            try:
                covariance = tuple(float(v) for v in pose.covariance)
            except (AttributeError, TypeError):
                covariance = ()
            return TagDetection(
                tag_id=tag_id,
                position=(float(pose.pose.position.x),
                          float(pose.pose.position.y),
                          float(pose.pose.position.z)),
                quaternion=(float(pose.pose.orientation.x),
                            float(pose.pose.orientation.y),
                            float(pose.pose.orientation.z),
                            float(pose.pose.orientation.w)),
                decision_margin=margin,
                covariance=covariance)

        # ROS 2 Humble apriltag_msgs/AprilTagDetection 无 pose 字段：
        # 3D 位姿由 apriltag_ros 广播在 TF (camera_frame -> tag<family>:<id>)。
        cam_frame = str(self._p("camera_frame") or header.frame_id or "").strip()
        if not cam_frame:
            return None
        tag_frame = str(self._p("tag_frame") or "").strip()
        if not tag_frame:
            tag_frame = default_tag_frame(
                getattr(detection, "family", ""), tag_id,
                fallback_family=str(self._p("tag_family")))
        stamp = Time.from_msg(header.stamp)
        timeout = Duration(seconds=max(0.0, float(self._p("tf_timeout_s"))))
        try:
            tf = self._tf_buffer.lookup_transform(
                cam_frame, tag_frame, stamp, timeout=timeout)
        except TransformException:
            return None
        t = tf.transform.translation
        q = tf.transform.rotation
        return TagDetection(
            tag_id=tag_id,
            position=(float(t.x), float(t.y), float(t.z)),
            quaternion=(float(q.x), float(q.y), float(q.z), float(q.w)),
            decision_margin=margin)

    def _publish(self, pose, var_xy, var_yaw, source_msg):
        out = PoseWithCovarianceStamped()
        # 用检测消息的时间戳：对接器按到达时刻判过期，这里保留原始时序。
        out.header.stamp = source_msg.header.stamp
        out.header.frame_id = str(self._p("station_frame"))
        out.pose.pose.position.x = float(pose[0])
        out.pose.pose.position.y = float(pose[1])
        qx, qy, qz, qw = _quaternion_from_yaw(float(pose[2]))
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        _ = (qx, qy)
        # 只填 x/y/yaw 对角项，其余保持 0（下游只读这三项）。
        out.pose.covariance[0] = float(var_xy)
        out.pose.covariance[7] = float(var_xy)
        out.pose.covariance[35] = float(var_yaw)
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = AprilTagPoseNode()
    except RuntimeError as exc:
        print("[apriltag_pose_node] 启动失败：%s" % exc)
        rclpy.try_shutdown()
        return
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
