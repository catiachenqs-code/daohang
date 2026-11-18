#!/usr/bin/env python3
"""轻档变化更新节点：消费变化事件 → 语义/盲补策略 → 在线补丁 costmap。

2026-10-17 修订（review fix）：
  - 状态机改为“清除语义”：delete / off_path / block_corridor 都会撤销同名
    旧补丁，不再出现“挪走后旧位置还标着”的幽灵；
  - 新增 ``strategy`` 参数，一条代码路径支持四臂对照：
      semantic      分类器（默认）：off_path 不标、block_path 标、corridor 抑制
      blind         盲补：所有 material_pile spawn/move 都标（复现旧 baseline）
      semantic_slow 分类器 + corridor 事件时发布 /navigation/speed_scale 降速
  - 新增 ``enable_tiering``：四臂对照建议关掉，避免重档稀疏标记混入；
  - 旧 ``patch_slow`` 已废弃；只有 ``semantic_slow`` 会发布
    ``/navigation/speed_scale``。名字保留在历史日志里，不再作为参数值。

数据流：
  /navigation/change_event (String JSON)
    → ChangeClassifier（仅 semantic*）
    → PatchState（纯逻辑在 change_patch_logic，可测）
    → 2Hz 发布 /change_patches (PointCloud2, map 系)
    → Nav2 两张 costmap 的 obstacle_layer_patch 消费
  semantic_slow 额外发布 /navigation/speed_scale (Float32) 给 cmd_vel 限幅节点。
  重档触发时（enable_tiering）额外发布 /navigation/rebuild_waypoints
  (PoseArray, map 系) 给重建执行器——无订阅者时零影响。

A/B 开关：本节点不启动 = 增量层无源 = costmap 与 baseline 完全一致。
"""
import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy
from geometry_msgs.msg import Pose, PoseArray
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32, Header, String

from .change_assessor import ChangeAssessor
from .change_classifier import make_classifier
from .change_patch_logic import PatchState, pile_cloud_points

# patrol_a 的 4 个目标（与 tasks/patrol_a.yaml 同步）
_TASK_GOALS = [(3.5, 3.2), (8.0, 4.4), (9.8, 1.3), (2.6, 2.2)]
# 门洞（唯一东西通路）
_DOOR_GAPS = [(5.7, 3.4, 1.0)]
_STRATEGIES = ("semantic", "blind", "semantic_slow")


def _as_bool(value):
    """launch 传入的 bool 可能是字符串，不能直接 bool('false')。"""
    if isinstance(value, str):
        return value.strip().lower() in ("true", "1", "yes", "on")
    return bool(value)


class ChangeCostmapPatcher(Node):

    def __init__(self):
        super().__init__("change_costmap_patcher")
        # 时钟域决定点云时间戳与 TF 缓冲是否同域：不设 use_sim_time 的
        # 话点云是墙钟时间戳（与仿真 TF 缓冲差几个数量级）→ 变换查询静默
        # 丢弃全部观测。仿真默认 true；实车（无 /clock）从 launch 传 false。
        # 注意：rclpy 对 use_sim_time 有内置自动声明——直接 declare 会抛
        # ParameterAlreadyDeclaredException、节点启动即死。必须 has_parameter
        # 守卫（2026-11-13 学费，与 limiter 同源）。
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.declare_parameter("event_topic", "/navigation/change_event")
        self.declare_parameter("patch_topic", "/change_patches")
        self.declare_parameter("rebuild_topic", "/navigation/rebuild_waypoints")
        self.declare_parameter("speed_topic", "/navigation/speed_scale")
        self.declare_parameter("publish_hz", 2.0)
        self.declare_parameter("pile_radius", 0.29)     # rebar_mesh 半宽实测
        self.declare_parameter("ring_points", 16)
        self.declare_parameter("z_height", 0.20)
        self.declare_parameter("enabled_tags", ["material_pile"])
        self.declare_parameter("strategy", "semantic")
        self.declare_parameter("enable_tiering", True)  # 保留 HEAD v5 行为；四臂显式 false
        self.declare_parameter("corridor_speed_scale", 0.5)
        self.declare_parameter("corridor_hold_s", 0.0)   # 0 = 保持到进程结束
        self.declare_parameter("publish_empty", True)
        # 实车移植（2026-10-28）：任务航点/门洞/出生点参数化，默认=仿真
        # lab 世界坐标（仿真 launch 不传 → 行为不变）；实车按实测场地传。
        # 格式注意（2026-11-13 修复）：ROS 2 参数不支持嵌套数组，必须用
        # 一维扁平数组——task_goals=[x1,y1,x2,y2,...]，door_gaps=[x,y,半宽,...]。
        # 旧的嵌套写法会让节点启动即死（TypeError），此前毒掉四臂数据。
        self.declare_parameter(
            "task_goals", [float(v) for g in _TASK_GOALS for v in g])
        self.declare_parameter(
            "door_gaps", [float(v) for g in _DOOR_GAPS for v in g])
        self.declare_parameter("spawn_point", [2.3, 2.4])

        self.strategy = str(self.get_parameter("strategy").value)
        if self.strategy not in _STRATEGIES:
            self.get_logger().warning(
                f"未知 strategy={self.strategy!r}，回退 semantic")
            self.strategy = "semantic"
        self.enable_tiering = _as_bool(
            self.get_parameter("enable_tiering").value)
        self.speed_enabled = (self.strategy == "semantic_slow")
        self.corridor_speed = float(
            self.get_parameter("corridor_speed_scale").value)
        self.corridor_hold_s = float(
            self.get_parameter("corridor_hold_s").value)
        self.publish_empty = _as_bool(
            self.get_parameter("publish_empty").value)
        self._speed_scale = 1.0
        self._corridor_until = None

        self.state = PatchState(
            tuple(self.get_parameter("enabled_tags").value))
        # 一维扁平数组 → 元组（成对 task_goals / 成组 door_gaps）
        _fg = [float(v) for v in self.get_parameter("task_goals").value]
        _fd = [float(v) for v in self.get_parameter("door_gaps").value]
        self.classifier = make_classifier(
            [(_fg[i], _fg[i + 1]) for i in range(0, len(_fg) - 1, 2)],
            door_gaps=[(_fd[i], _fd[i + 1], _fd[i + 2])
                       for i in range(0, len(_fd) - 2, 3)],
            spawn=tuple(map(float, self.get_parameter("spawn_point").value)))
        # 三档：默认关闭；打开时只影响重档稀疏标记，不改变“标不标”的决策。
        self.assessor = ChangeAssessor(heavy_event_threshold=8)
        self.current_tier = "light"
        self.rebuild_waypoints = []
        self.radius = float(self.get_parameter("pile_radius").value)
        self._base_ring = int(self.get_parameter("ring_points").value)
        self.ring = self._base_ring
        self.z = float(self.get_parameter("z_height").value)

        # RELIABLE 发布：向下兼容 RELIABLE/BEST_EFFORT 两种订阅端
        self.pub = self.create_publisher(
            PointCloud2, self.get_parameter("patch_topic").value,
            QoSProfile(depth=5, reliability=QoSReliabilityPolicy.RELIABLE,
                       history=QoSHistoryPolicy.KEEP_LAST))
        self.speed_pub = self.create_publisher(
            Float32, self.get_parameter("speed_topic").value, 10)
        # 重档航点 PoseArray：与 /change_patches 同款 2Hz 持续发布模式，
        # 晚启动的执行器也能收到（2026-10-28 接执行器）
        self.rebuild_pub = self.create_publisher(
            PoseArray, self.get_parameter("rebuild_topic").value,
            QoSProfile(depth=5, reliability=QoSReliabilityPolicy.RELIABLE,
                       history=QoSHistoryPolicy.KEEP_LAST))
        self.create_subscription(
            String, self.get_parameter("event_topic").value,
            self._on_event, 10)
        hz = float(self.get_parameter("publish_hz").value)
        self.create_timer(1.0 / hz, self._publish)
        self.get_logger().info(
            f"patcher strategy={self.strategy} tiering={self.enable_tiering} "
            f"speed_limit={self.speed_enabled}")

    # ------------------------------------------------------------ event
    def _blind_category(self, ev):
        """盲补臂：material_pile 的 spawn/move 全部标记；结构/delete 清除。"""
        if ev.get("action") == "delete":
            return "delete"
        tag = ev.get("tag", "material_pile")
        if tag not in self.state.enabled_tags:
            return "off_path"
        return "block_path"

    def _set_speed(self, scale, reason=""):
        self._speed_scale = float(scale)
        if self.corridor_hold_s > 0:
            self._corridor_until = self.get_clock().now().nanoseconds * 1e-9 \
                + self.corridor_hold_s
        else:
            self._corridor_until = None
        self.speed_pub.publish(Float32(data=self._speed_scale))
        self.get_logger().info(
            f"speed_scale={self._speed_scale:.2f} ({reason})")

    def _maybe_reset_speed(self):
        if self._corridor_until is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now >= self._corridor_until:
            self._speed_scale = 1.0
            self._corridor_until = None
            self.speed_pub.publish(Float32(data=1.0))
            self.get_logger().info("speed_scale 回 1.0（corridor hold 结束）")

    def _on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"事件 JSON 非法: {msg.data[:80]}")
            return

        # ---- 三档（可选）：只影响重档的稀疏标记 ----
        if self.enable_tiering:
            self.assessor.add_event(ev)
            tier, conf, reason, region = self.assessor.assess()
            if tier != self.current_tier:
                self.get_logger().info(
                    f"档位切换: {self.current_tier} → {tier} "
                    f"({reason}, conf={conf:.2f})")
                self.current_tier = tier
                self.ring = 2 if tier == "heavy" else self._base_ring
                if tier == "heavy" and region:
                    self.rebuild_waypoints = self.assessor.region_waypoints()
                    self.get_logger().info(
                        f"重档 {region}: 稀疏标记 ring={self.ring}，"
                        f"生成 {len(self.rebuild_waypoints)} 个重建航点，"
                        f"发布 {self.get_parameter('rebuild_topic').value}")
                    self._publish_rebuild()

        # ---- 分类：盲补 vs 语义 ----
        if self.strategy == "blind":
            cat = self._blind_category(ev)
            conf = 1.0
            segs = []
            strat = "patch"
        else:
            cat, conf, segs, strat = self.classifier.classify(ev)

        name = str(ev.get("name", "?"))

        # ---- corridor：抑制（semantic）或抑制+降速（semantic_slow） ----
        if cat == "block_corridor":
            if self.speed_enabled:
                self._set_speed(self.corridor_speed,
                                f"corridor {name} -> suppress+slow")
            else:
                self.get_logger().info(
                    f"corridor suppression {name}: 不标全局图"
                    f"（strategy={self.strategy}）")
        elif cat == "block_path" and self.speed_enabled:
            # 路径上但可绕行：不降速，避免把“能绕”也拖慢
            self._maybe_reset_speed()

        # ---- 状态机：无论什么分类都要进状态（清除语义） ----
        name, action, changed = self.state.apply(ev, cat)
        if action in ("ignored_schema", "ignored_action"):
            self.get_logger().warning(f"{name}: {action}")
            return
        if action.startswith("cleared_") or action == "delete":
            if changed:
                self.get_logger().info(
                    f"撤销 {name}: {action}（活跃补丁 {self.state.active}）")
            elif action == "delete":
                self.get_logger().info(f"删除 {name}: 未被标记，无需撤销")
        elif action in ("spawn", "move"):
            cur = self.state.piles.get(name, {})
            self.get_logger().info(
                f"补丁 {action} {name} -> ({cur.get('x', '-')}, "
                f"{cur.get('y', '-')}) 活跃补丁 {self.state.active} "
                f"(cat={cat}, conf={conf:.2f}, segs={segs})")

    # ------------------------------------------------------------ publish
    def _publish_rebuild(self):
        """重档重建航点 → PoseArray（map 系，无朝向语义，orientation.w=1）。"""
        pa = PoseArray()
        pa.header.frame_id = "map"
        pa.header.stamp = self.get_clock().now().to_msg()
        for x, y in self.rebuild_waypoints:
            p = Pose()
            p.position.x = float(x)
            p.position.y = float(y)
            p.orientation.w = 1.0
            pa.poses.append(p)
        self.rebuild_pub.publish(pa)

    def _publish(self):
        self._maybe_reset_speed()
        if self.rebuild_waypoints:
            self._publish_rebuild()
        pts = pile_cloud_points(self.state.piles, self.radius, self.ring,
                                self.z)
        if not pts and not self.publish_empty:
            return
        h = Header()
        h.frame_id = "map"
        h.stamp = self.get_clock().now().to_msg()
        self.pub.publish(point_cloud2.create_cloud_xyz32(h, pts))
        # 持续发布 scale：限幅节点有 timeout，不能只发一次
        self.speed_pub.publish(Float32(data=self._speed_scale))


def main(args=None):
    rclpy.init(args=args)
    node = ChangeCostmapPatcher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
