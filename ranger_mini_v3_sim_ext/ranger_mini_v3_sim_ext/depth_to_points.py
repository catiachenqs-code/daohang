#!/usr/bin/env python3
"""将 /depth/image_raw + /depth/camera_info 转换为 TF 有效坐标系 (d435_link) 下的 /depth/points。"""
from __future__ import annotations

from typing import Optional, Tuple

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField

from .depth_projection import (
    decode_depth_buffer,
    depth_image_to_flu_points,
    pack_flu_points_xyz,
)


class DepthToPointsNode(Node):
    """异步缓存内参并把深度图反投影为 d435_link 下的 PointCloud2。"""

    def __init__(self):
        super().__init__("d435_point_cloud_xyz")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.declare_parameter("depth_topic", "/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/depth/camera_info")
        self.declare_parameter("points_topic", "/depth/points")
        self.declare_parameter("output_frame", "d435_link")
        self.declare_parameter("decimation", 1)
        self.declare_parameter("max_publish_hz", 6.0)
        self.declare_parameter("min_depth", 0.10)
        self.declare_parameter("max_depth", 6.0)

        self._intrinsics: Optional[Tuple[float, float, float, float]] = None
        self._last_pub_mono: float = 0.0
        self._fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        # RELIABLE 发布同时兼容 RELIABLE (costmap/collision_monitor) 与 BEST_EFFORT (targetperception) 订阅方
        pub_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._pub = self.create_publisher(
            PointCloud2, self.get_parameter("points_topic").value, pub_qos
        )
        self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self._on_info,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            Image,
            self.get_parameter("depth_topic").value,
            self._on_depth,
            qos_profile_sensor_data,
        )

    def _on_info(self, msg: CameraInfo):
        if len(msg.k) >= 6 and msg.k[0] > 0.0 and msg.k[4] > 0.0:
            self._intrinsics = (
                float(msg.k[0]),
                float(msg.k[4]),
                float(msg.k[2]),
                float(msg.k[5]),
            )

    def _on_depth(self, msg: Image):
        if self._intrinsics is None:
            return
        import time
        max_hz = float(self.get_parameter("max_publish_hz").value)
        now_mono = time.monotonic()
        if max_hz > 0.0 and (now_mono - self._last_pub_mono) < (1.0 / max_hz):
            return
        self._last_pub_mono = now_mono
        try:
            depth = decode_depth_buffer(
                bytes(msg.data),
                msg.height,
                msg.width,
                msg.encoding,
                bool(msg.is_bigendian),
            )
            fx, fy, cx, cy = self._intrinsics
            pts = depth_image_to_flu_points(
                depth,
                fx=fx,
                fy=fy,
                cx=cx,
                cy=cy,
                decimation=int(self.get_parameter("decimation").value),
                min_depth=float(self.get_parameter("min_depth").value),
                max_depth=float(self.get_parameter("max_depth").value),
            )
        except ValueError as exc:
            self.get_logger().warn(f"深度转点云失败: {exc}")
            return

        blob, count, step = pack_flu_points_xyz(pts)
        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = (
            str(self.get_parameter("output_frame").value).strip() or msg.header.frame_id
        )
        out.height = 1
        out.width = count
        out.fields = self._fields
        out.is_bigendian = False
        out.point_step = step
        out.row_step = step * count
        out.data = blob
        out.is_dense = True
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DepthToPointsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
