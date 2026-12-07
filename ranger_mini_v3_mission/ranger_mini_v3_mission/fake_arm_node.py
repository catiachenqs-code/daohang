#!/usr/bin/env python3
"""``fake_arm_node``：L5 假机械臂交接节点（供导航侧闭环与补站测试）。

提供：
- ``/work_at_station`` (``ranger_mini_v3_interfaces/action/WorkAtStation``)：
  收到作业请求后把 ``/arm/stowed`` 置 False，模拟视觉找点与绑扎并发布反馈，
  完成后恢复 ``/arm/stowed=True``（除非 ``leave_unstowed=true``），并返回已完成与
  够不着的节点列表；
- ``/arm/stowed`` (``std_msgs/Bool``, ``TRANSIENT_LOCAL``)：10 Hz 持续发布收起状态。
"""
from __future__ import annotations

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor

try:  # Humble 下 RCLError 只从 pybind 模块导出，rclpy.exceptions 里没有
    from rclpy._rclpy_pybind11 import RCLError as _RCLError
except Exception:  # pragma: no cover
    _RCLError = RuntimeError
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

from ranger_mini_v3_interfaces.action import WorkAtStation

from .fake_arm_logic import FakeArmConfig, FakeArmEvaluator
from .taskmap_io import quaternion_to_yaw


class FakeArmNode(Node):
    """假机械臂动作服务器 + ``/arm/stowed`` 发布器。"""

    def __init__(self):
        super().__init__("fake_arm_node")
        self.declare_parameter("work_action", "/work_at_station")
        self.declare_parameter("arm_stowed_topic", "/arm/stowed")
        self.declare_parameter("work_duration_s", 0.5)
        self.declare_parameter("arm_offset_x", 0.25)
        self.declare_parameter("arm_offset_y", 0.0)
        self.declare_parameter("arm_offset_z", 0.0)
        self.declare_parameter("r_min", 0.40)
        self.declare_parameter("r_max", 1.15)
        self.declare_parameter("z_min", -0.20)
        self.declare_parameter("z_max", 1.30)
        self.declare_parameter("fail_once_node_ids", [0])
        self.declare_parameter("always_unreachable_node_ids", [0])
        self.declare_parameter("leave_unstowed", False)
        self.declare_parameter("initial_stowed", True)

        fail_once = [int(v) for v in self.get_parameter("fail_once_node_ids").value if int(v) > 0]
        always_bad = [int(v) for v in self.get_parameter("always_unreachable_node_ids").value if int(v) > 0]
        self._cfg = FakeArmConfig(
            arm_offset_x=float(self.get_parameter("arm_offset_x").value),
            arm_offset_y=float(self.get_parameter("arm_offset_y").value),
            arm_offset_z=float(self.get_parameter("arm_offset_z").value),
            r_min=float(self.get_parameter("r_min").value),
            r_max=float(self.get_parameter("r_max").value),
            z_min=float(self.get_parameter("z_min").value),
            z_max=float(self.get_parameter("z_max").value),
            fail_once_node_ids=tuple(fail_once),
            always_unreachable_node_ids=tuple(always_bad),
            leave_unstowed=bool(self.get_parameter("leave_unstowed").value),
        )
        self._evaluator = FakeArmEvaluator(self._cfg)
        self._stowed_lock = threading.Lock()
        self._stowed = bool(self.get_parameter("initial_stowed").value)

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._cb_group = ReentrantCallbackGroup()
        self._stowed_pub = self.create_publisher(
            Bool, self.get_parameter("arm_stowed_topic").value, qos
        )
        self._publish_stowed()
        self.create_timer(0.1, self._publish_stowed, callback_group=self._cb_group)
        self._server = ActionServer(
            self,
            WorkAtStation,
            self.get_parameter("work_action").value,
            execute_callback=self._execute,
            goal_callback=lambda _g: GoalResponse.ACCEPT,
            cancel_callback=lambda _h: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self.get_logger().info(
            f"fake_arm_node 就绪：action={self.get_parameter('work_action').value} "
            f"stowed={self._stowed} fail_once={fail_once} always_bad={always_bad}"
        )

    def _set_stowed(self, val: bool):
        with self._stowed_lock:
            self._stowed = bool(val)
        self._stowed_pub.publish(Bool(data=bool(val)))

    def _publish_stowed(self):
        with self._stowed_lock:
            val = self._stowed
        self._stowed_pub.publish(Bool(data=bool(val)))

    def _execute(self, goal_handle):
        req = goal_handle.request
        self._set_stowed(False)
        nodes = [
            (n.id, n.position.x, n.position.y, n.position.z)
            for n in req.assigned_nodes
        ]
        if not nodes and req.node_ids:
            nodes = [(int(nid), 0.0, 0.0, 0.5) for nid in req.node_ids]

        q = req.target_in_base.pose.orientation
        norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
        tyaw = quaternion_to_yaw(q.x, q.y, q.z, q.w) if norm > 1e-6 else 0.0
        target_in_base = (
            float(req.target_in_base.pose.position.x),
            float(req.target_in_base.pose.position.y),
            tyaw,
        )

        total = max(1, len(nodes))
        steps = 4
        dur = max(0.05, float(self.get_parameter("work_duration_s").value))
        for i in range(1, steps + 1):
            if goal_handle.is_cancel_requested:
                if not self._cfg.leave_unstowed:
                    self._set_stowed(True)
                goal_handle.canceled()
                res = WorkAtStation.Result()
                res.success = False
                res.detail = "作业被取消"
                return res
            fb = WorkAtStation.Feedback()
            fb.progress = float(i) / float(steps)
            fb.completed_count = int((i * total) // steps)
            fb.total_count = total
            fb.current_stage = "tying" if i < steps else "stowing"
            goal_handle.publish_feedback(fb)
            time.sleep(dur / steps)

        outcome = self._evaluator.evaluate(target_in_base, nodes)
        if not self._cfg.leave_unstowed:
            self._set_stowed(True)

        res = WorkAtStation.Result()
        res.success = bool(outcome.success)
        res.completed_node_ids = [int(v) for v in outcome.completed_node_ids]
        res.unreachable_node_ids = [int(v) for v in outcome.unreachable_node_ids]
        res.detail = outcome.detail
        goal_handle.succeed()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = FakeArmNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException, _RCLError):
        # 仿真收尾时上下文先失效，spin 会在 wait set 上抛
        # "failed to initialize wait set: context is not valid"。属正常退出路径。
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
