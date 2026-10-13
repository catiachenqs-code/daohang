#!/usr/bin/env python3
"""轻档变化更新节点（W2）：消费变化事件 → 在线补丁 costmap（STVL 层）。

设计契约（与 NavPatch 划界一致，2026-10-11 开工）：
  - 只动在线障碍层（STVL 增量层），**永不碰静态地图**——静态图的过时留给中/重档；
  - 只吃 tag 白名单（material_pile）——"料堆 vs 结构"的语义分档从这里开始；
  - 增量：spawn/move → 在新位姿持续发布标记点云；delete → 停发（STVL 体素
    按 voxel_decay 衰减消失）——删除免费获得撤销语义。

数据流：
  /navigation/change_event (String JSON, scenario_runner 产)
    → PileTracker 状态机（纯逻辑在 change_patch_logic，可测）
    → 2Hz 汇总发布 /change_patches (PointCloud2, map 系)
    → nav2 两张 costmap 里的 stvl_change_layer 消费

A/B 开关：本节点不启动 = 增量层无源 = costmap 与 baseline 完全一致。
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String

from .change_patch_logic import PileTracker, pile_cloud_points


class ChangeCostmapPatcher(Node):

    def __init__(self):
        super().__init__("change_costmap_patcher")
        # 栈内全仿真时钟：本节点不设 use_sim_time 的话，点云时间戳是墙钟
        # （与 TF 缓冲差几个数量级）→ STVL 变换查询静默丢弃全部观测
        #（2026-10-12 冒烟实锤：发布在流、costmap 不动）
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.declare_parameter("event_topic", "/navigation/change_event")
        self.declare_parameter("patch_topic", "/change_patches")
        self.declare_parameter("publish_hz", 2.0)
        self.declare_parameter("pile_radius", 0.29)     # rebar_mesh 半宽实测
        self.declare_parameter("ring_points", 16)
        self.declare_parameter("z_height", 0.20)
        self.declare_parameter("enabled_tags", ["material_pile"])

        self.tracker = PileTracker(
            tuple(self.get_parameter("enabled_tags").value))
        self.radius = float(self.get_parameter("pile_radius").value)
        self.ring = int(self.get_parameter("ring_points").value)
        self.z = float(self.get_parameter("z_height").value)

        # RELIABLE 发布：向下兼容 RELIABLE/BEST_EFFORT 两种订阅端——
        # BEST_EFFORT 发布遇 RELIABLE 订阅（STVL 可能如此）= QoS 不匹配零投递
        from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
        self.pub = self.create_publisher(
            PointCloud2, self.get_parameter("patch_topic").value,
            QoSProfile(depth=5, reliability=QoSReliabilityPolicy.RELIABLE,
                       history=QoSHistoryPolicy.KEEP_LAST))
        self.create_subscription(
            String, self.get_parameter("event_topic").value,
            self._on_event, 10)
        hz = float(self.get_parameter("publish_hz").value)
        self.create_timer(1.0 / hz, self._publish)

    def _on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"事件 JSON 非法: {msg.data[:80]}")
            return
        name, action = self.tracker.apply(ev)
        if name is not None:
            cur = self.tracker.piles.get(name, {})
            self.get_logger().info(
                f"补丁 {action} {name} -> ({cur.get('x', '-')}, "
                f"{cur.get('y', '-')}) 活跃堆数 {len(self.tracker.piles)}")

    def _publish(self):
        if not self.tracker.piles:
            return
        pts = pile_cloud_points(self.tracker.piles, self.radius, self.ring,
                                self.z)
        h = Header()
        h.frame_id = "map"
        h.stamp = self.get_clock().now().to_msg()
        self.pub.publish(point_cloud2.create_cloud_xyz32(h, pts))


def main(args=None):
    rclpy.init(args=args)
    node = ChangeCostmapPatcher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
