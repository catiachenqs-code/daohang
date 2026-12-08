"""stationplan_node：S2 停靠规划 ROS 2 节点（薄适配层）。

提供 ``PlanStations`` 服务（默认名 ``plan_stations``）：输入 TaskMap +
机器人位姿，返回有序 StationPlan。可选订阅 OccupancyGrid（参数
``costmap_topic``，空字符串 = 不用栅格，视为全自由）。

所有参数从 config/stationplan.yaml 读取（经 --ros-args --params-file），
默认值与假设说明见 config.py 与 README。
"""
from dataclasses import replace

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from ranger_mini_v3_interfaces.msg import TargetSupportPrior
from ranger_mini_v3_interfaces.srv import PlanStations
from tf2_ros import Buffer, TransformException, TransformListener

try:  # Humble 下 RCLError 只从 pybind11 模块导出，没有公开别名
    from rclpy._rclpy_pybind11 import RCLError as _RCLError
    from rclpy.executors import ExternalShutdownException as _ExternalShutdown
except Exception:  # pragma: no cover - 老版本 rclpy 没有该导出
    _RCLError = RuntimeError
    _ExternalShutdown = RuntimeError

from .config import PARAM_DEFAULTS, params_from_mapping
from .geometry import Pose2D
from .msg_adapters import (occupancy_from_msg, plan_to_msg,
                           pose2d_from_msg, task_from_msg,
                           yaw_from_quaternion)
from .occupancy import TransformedOccupancyAdapter, from_map_yaml
from .planner import PlanResult, plan_stations


class StationPlanNode(Node):
    """S2 停靠规划服务节点。"""

    def __init__(self):
        super().__init__("stationplan_node")
        for name, default in PARAM_DEFAULTS.items():
            self.declare_parameter(name, default)

        mapping = {
            name: self.get_parameter(name).value
            for name in PARAM_DEFAULTS
        }
        self._reach, self._params = params_from_mapping(mapping)
        self._occupancy = None
        self._occupancy_frame = str(mapping.get("map_frame", "map") or "map").strip()
        self._tf_timeout_s = float(mapping.get("tf_timeout_s", 0.20))
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        # 静态地图（map_server 风格 yaml）：给规划器一张真实实验室栅格。
        # 实时栅格（costmap_topic）到达后会覆盖它。
        map_yaml = str(mapping.get("map_yaml", "") or "").strip()
        if map_yaml:
            try:
                self._occupancy = from_map_yaml(
                    map_yaml,
                    unknown_is_occupied=bool(mapping["unknown_as_occupied"]),
                    occupied_threshold=int(mapping["occupied_threshold"]),
                    half_length=float(mapping["footprint_half_length"]),
                    half_width=float(mapping["footprint_half_width"]))
                self.get_logger().info(
                    "已加载静态地图 %s（%dx%d 格，%.3f m）"
                    % (map_yaml, self._occupancy.width, self._occupancy.height,
                       self._occupancy.resolution))
            except (OSError, ValueError) as exc:
                self.get_logger().error("静态地图加载失败 %s：%s" % (map_yaml, exc))
                self._occupancy = None

        topic = str(mapping["costmap_topic"]).strip()
        if topic:
            self.create_subscription(
                OccupancyGrid, topic, self._on_grid, qos_profile_sensor_data)
            self.get_logger().info("订阅占据栅格: %s" % topic)
        else:
            self.get_logger().info("未配置 costmap_topic，按全自由空间规划")

        # 可选支撑外廓先验（latched）：任务 extent 只写网片本体时，用它补全物理外廓。
        self._support_outer_half = None
        support_topic = str(mapping.get("support_prior_topic", "") or "").strip()
        if support_topic:
            latched_qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(
                TargetSupportPrior, support_topic, self._on_support_prior,
                latched_qos)
            self.get_logger().info("订阅支撑外廓先验: %s" % support_topic)

        self.create_service(PlanStations, "plan_stations", self._handle_plan)
        self.get_logger().info("stationplan_node 就绪：服务 plan_stations")

    def _on_support_prior(self, msg):
        """缓存支撑外廓半尺寸；enabled=false 或半尺寸非正时清空。"""
        if (not bool(msg.enabled)
                or float(msg.outer_half_x) <= 0.0
                or float(msg.outer_half_y) <= 0.0):
            self._support_outer_half = None
            return
        self._support_outer_half = (float(msg.outer_half_x),
                                    float(msg.outer_half_y))

    def _on_grid(self, msg):
        """缓存最新栅格；节点为单线程执行器，服务回调不会与其交错。"""
        self._occupancy = occupancy_from_msg(
            msg,
            unknown_is_occupied=bool(
                self.get_parameter("unknown_as_occupied").value),
            occupied_threshold=int(
                self.get_parameter("occupied_threshold").value),
        )
        if msg.header.frame_id:
            self._occupancy_frame = str(msg.header.frame_id).strip()

    def _occupancy_for_frame(self, task_frame: str):
        if self._occupancy is None:
            return None
        if not task_frame or task_frame == self._occupancy_frame:
            return self._occupancy
        try:
            tf = self._tf_buffer.lookup_transform(
                self._occupancy_frame, task_frame, Time(),
                timeout=Duration(seconds=self._tf_timeout_s))
            yaw = yaw_from_quaternion(tf.transform.rotation)
            pose = Pose2D(float(tf.transform.translation.x),
                          float(tf.transform.translation.y), yaw)
            return TransformedOccupancyAdapter(self._occupancy, pose)
        except TransformException as exc:
            self.get_logger().warn(
                "TaskMap 在 %s，栅格在 %s，TF 不可用（%s）；本次按无栅格规划"
                % (task_frame, self._occupancy_frame, exc))
            return None

    def _handle_plan(self, request, response):
        task = task_from_msg(request.task_map)
        robot = pose2d_from_msg(request.robot_pose)

        task_frame = request.task_map.header.frame_id
        robot_frame = request.robot_pose.header.frame_id
        if task_frame and robot_frame and task_frame != robot_frame:
            response.success = False
            response.message = ("坐标系不一致：TaskMap 在 %s，robot_pose 在 %s"
                                % (task_frame, robot_frame))
            response.plan = plan_to_msg(
                PlanResult(False, response.message, task.map_id, task.frame_id),
                self.get_clock().now().to_msg())
            return response

        frame = task_frame or robot_frame or "map"
        if task.frame_id != frame:
            task = replace(task, frame_id=frame)

        occupancy = self._occupancy_for_frame(frame)
        result = plan_stations(
            task, robot, self._reach, self._params, occupancy,
            support_outer_half=self._support_outer_half)

        response.success = bool(result.ok)
        response.message = result.message
        response.plan = plan_to_msg(result, self.get_clock().now().to_msg())
        self.get_logger().info(result.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = StationPlanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except (_ExternalShutdown, _RCLError) as exc:
        # 仿真收尾（Ctrl-C / SIGTERM 后上下文先失效）时 spin 会在 wait set 上抛
        # "context not valid"。属正常退出路径，不应把 traceback 打进仿真日志。
        print(f"stationplan_node spin 退出：{exc}", flush=True)
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
