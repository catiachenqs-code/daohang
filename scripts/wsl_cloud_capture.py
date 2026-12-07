#!/usr/bin/env python3
"""M2 定点诊断用点云/位姿采样器。

目的：把 ``/depth/points`` 原始帧与同时刻的 TF 链（map->odom->base_link->
深度相机）落盘，供离线脚本 ``offline_flat_repro.py`` 用**真实点云**复现
``fit_target`` 的分支选择，从根上区分"平放半中心外推方向"与"z 高度带
混入角墩顶面"两种假设。

用法（与 wsl_m2_gazebo_verify.sh 同环境变量）：
    python3 wsl_cloud_capture.py --out /tmp/m2_capture --period 0.5

产物：``<out>/frame_000123.npz``，字段
    stamp, frame_id, pts(N,3 float32), tf_map_odom(3), tf_odom_base(3),
    tf_odom_cam(3), target_pose(3 或 nan), locked(bool)
"""
import argparse
import math
import os
import threading

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from ranger_mini_v3_targetperception.cloud_ops import unpack_pointcloud2_xyz


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Capture(Node):
    def __init__(self, out_dir, period, stride, max_frames):
        super().__init__('m2_cloud_capture')
        self.out_dir = out_dir
        self.period = float(period)
        self.stride = int(stride)
        self.max_frames = int(max_frames)
        os.makedirs(out_dir, exist_ok=True)

        self._lock = threading.Lock()
        self._latest = None
        self._target = None
        self._locked = False
        self._count = 0
        self._last_wall = 0.0

        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.create_subscription(PointCloud2, '/depth/points', self._on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped,
                                 '/target_perception/target_pose',
                                 self._on_target, 10)
        self.create_subscription(Bool, '/target_perception/locked',
                                 self._on_locked, 10)
        self.create_timer(0.2, self._tick)
        self.get_logger().info(
            f'capture ready -> {out_dir} period={self.period}s stride={self.stride}')

    def _on_cloud(self, msg):
        try:
            pts = unpack_pointcloud2_xyz(msg, stride_step=self.stride)
        except ValueError:
            return
        if pts.shape[0] == 0:
            return
        with self._lock:
            self._latest = (float(msg.header.stamp.sec) + 1e-9 * float(msg.header.stamp.nanosec),
                            str(msg.header.frame_id or '').strip(), pts)

    def _on_target(self, msg):
        p = msg.pose.pose
        with self._lock:
            self._target = (float(p.position.x), float(p.position.y),
                            _yaw(p.orientation))

    def _on_locked(self, msg):
        with self._lock:
            self._locked = bool(msg.data)

    def _lookup(self, target, source):
        """返回完整 7 维变换 [x, y, z, qx, qy, qz, qw]，缺失为 NaN。"""
        try:
            tf = self.buf.lookup_transform(target, source, Time(),
                                           timeout=Duration(seconds=0.05))
        except TransformException:
            return np.full(7, np.nan)
        t = tf.transform.translation
        q = tf.transform.rotation
        return np.array([float(t.x), float(t.y), float(t.z),
                         float(q.x), float(q.y), float(q.z), float(q.w)])

    def _tick(self):
        import time as _time
        now = _time.monotonic()
        if now - self._last_wall < self.period:
            return
        with self._lock:
            latest = self._latest
            target = self._target
            locked = self._locked
        if latest is None:
            return
        if self._count >= self.max_frames:
            return
        self._last_wall = now
        stamp, frame_id, pts = latest
        cam = frame_id or 'base_link'
        data = {
            'stamp': np.float64(stamp),
            'frame_id': np.array(frame_id),
            'pts': pts.astype(np.float32),
            'tf_map_odom': self._lookup('map', 'odom'),
            'tf_odom_base': self._lookup('odom', 'base_link'),
            'tf_odom_cam': self._lookup('odom', cam),
            'tf_base_cam': self._lookup('base_link', cam),
            'target_pose': np.array(target if target is not None
                                    else (np.nan, np.nan, np.nan)),
            'locked': np.bool_(locked),
        }
        idx = self._count
        self._count += 1
        np.savez_compressed(os.path.join(self.out_dir, f'frame_{idx:05d}.npz'), **data)
        if idx % 20 == 0:
            self.get_logger().info(f'captured #{idx} pts={pts.shape[0]} frame={cam}')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='/tmp/m2_capture')
    ap.add_argument('--period', type=float, default=0.5)
    ap.add_argument('--stride', type=int, default=2)
    ap.add_argument('--max-frames', type=int, default=1200)
    args = ap.parse_args()

    rclpy.init()
    node = Capture(args.out, args.period, args.stride, args.max_frames)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f'capture total frames = {node._count}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
