#!/usr/bin/env python3
"""轻档变化更新节点（W2）：消费变化事件 → 语义分档 → 在线补丁 costmap。

设计契约（与 NavPatch 划界一致，2026-10-11 开工；2026-10-13 加语义分档）：
  - 只动在线障碍层（ObstacleLayer 增量层），**永不碰静态地图**；
  - **语义分档**（2026-10-13 A/B 实验驱动）：不是所有变化都该补标记——
    block_path → 补标记（规划器绕行）
    block_corridor → 补标记 + 收窄膨胀（给挤过机会，不封死）
    off_path → 忽略（省算力，避免 light 条件的反伤）
  - delete → 停发标记（ObstacleLayer 下一帧重算时自然清除）。

数据流：
  /navigation/change_event (String JSON)
    → ChangeClassifier 语义分档（纯逻辑在 change_classifier，可测）
    → PileTracker 状态机（纯逻辑在 change_patch_logic，可测）
    → 2Hz 汇总发布 /change_patches (PointCloud2, map 系)
    → nav2 两张 costmap 里的 obstacle_layer_patch 消费

A/B 开关：本节点不启动 = 增量层无源 = costmap 与 baseline 完全一致。
"""
import json

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String

from .change_assessor import ChangeAssessor
from .change_classifier import make_classifier
from .change_patch_logic import PileTracker, pile_cloud_points

# patrol_a 的 4 个目标（与 tasks/patrol_a.yaml 同步）
_TASK_GOALS = [(3.5, 3.2), (8.0, 4.4), (9.8, 1.3), (2.6, 2.2)]
# 门洞（唯一东西通路）
_DOOR_GAPS = [(5.7, 3.4, 1.0)]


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
        self.classifier = make_classifier(_TASK_GOALS, door_gaps=_DOOR_GAPS)
        # 三档联动：ChangeAssessor 根据事件数量和面积自动选择档位
        self.assessor = ChangeAssessor(heavy_event_threshold=8)
        self.current_tier = "light"  # 初始为轻档
        self.rebuild_waypoints = []  # 重档时的重建航点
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

        # 三档联动：先让 assessor 更新事件表并判定档位
        self.assessor.add_event(ev)
        tier, conf, reason, region = self.assessor.assess()
        if tier != self.current_tier:
            self.get_logger().info(
                f"🔄 档位切换: {self.current_tier} → {tier} "
                f"({reason}, conf={conf:.2f})")
            self.current_tier = tier
            if tier == "heavy" and region:
                # 重档时清空已有补丁标记——前几个事件在轻档时被标记了，
                # 但极端场景下任何标记都可能堵路（2026-10-16 三轮实验数据驱动）
                n_cleared = len(self.tracker.piles)
                if n_cleared > 0:
                    self.tracker.piles.clear()
                    self.get_logger().info(
                        f"重档清空 {n_cleared} 个已有补丁标记（纯激光避障模式）")
                self.rebuild_waypoints = self.assessor.region_waypoints()
                self.get_logger().info(
                    f"重档触发：重建区域 {region}，"
                    f"生成 {len(self.rebuild_waypoints)} 个巡逻航点")

        # 三档联动补丁策略（2026-10-16 两轮实验数据驱动）：
        # light → 补标记（帮助全局规划器绕行）
        # mid → 补标记（同 light，lifelong 在后台更新底图）
        # heavy → 不补标记（纯激光避障 SR=0.88 > 补标记 SR=0.75/0.50）
        #   极端场景下事件密集，任何标记都可能堵死唯一通路——
        #   让激光 obstacle_layer 全权处理（和 doorblock 的 patch_slow 同理）
        if self.current_tier == "heavy":
            self.get_logger().info(
                f"重档跳过补丁 {ev.get('name', '?')}: "
                f"事件密集，纯激光避障（防止 costmap 拥堵堵路）")
            return

        # 语义分档：判断该不该补标记
        cat, conf2, segs, strat = self.classifier.classify(ev)
        name = ev.get("name", "?")
        if cat == "off_path":
            self.get_logger().info(
                f"跳过 {name}: off_path（不影响任务路径，策略={strat}）")
            return
        if cat == "block_corridor":
            # patch_slow：门洞被封时**不在全局图上标记致命障碍**——
            # 那会封死唯一通路（2026-10-13 闭环实验证实：盲补 doorblock -0.30）。
            # 改为不标记，让激光 obstacle_layer 的局部避障处理（机器人减速挤过）。
            self.get_logger().info(
                f"patch_slow {name}: block_corridor（门洞事件，"
                f"不标全局图，靠激光局部避障+减速挤过）")
            return
        # block_path：正常补标记（规划器提前绕行）
        self.get_logger().info(
            f"分类 {name}: {cat} (conf={conf:.2f}, 段={segs}, 策略={strat})")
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
