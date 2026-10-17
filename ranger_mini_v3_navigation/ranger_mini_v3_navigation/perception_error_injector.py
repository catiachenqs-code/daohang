#!/usr/bin/env python3
"""感知误差注入节点：/navigation/change_event_gt -> 注入 FN/FP/pose/tag -> 事件话题。

用法（四臂/鲁棒性实验）：
  ros2 run ranger_mini_v3_navigation perception_error_injector --ros-args \
      -p fn_rate:=0.2 -p fp_rate:=0.1 -p pose_sigma:=0.15 -p seed:=7

上游 scenario_runner 的 event_topic 必须指向 ``input_topic``（默认 gt），
下游 patcher/logger 订阅 ``output_topic``。注入记录写进事件 JSON 的
``perception_error`` 字段，便于日志统计。
"""
import json
import random

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from .perception_errors import (
    DEFAULT_ROOM, corrupt_event,
)


class PerceptionErrorInjector(Node):

    def __init__(self):
        super().__init__("perception_error_injector")
        self.set_parameters([rclpy.parameter.Parameter(
            "use_sim_time", rclpy.Parameter.Type.BOOL, True)])
        self.declare_parameter("input_topic", "/navigation/change_event_gt")
        self.declare_parameter("output_topic", "/navigation/change_event")
        self.declare_parameter("fn_rate", 0.0)
        self.declare_parameter("fp_rate", 0.0)
        self.declare_parameter("pose_sigma", 0.0)
        self.declare_parameter("tag_flip_rate", 0.0)
        self.declare_parameter("seed", 7)
        self.declare_parameter("fp_prefix", "phantom")
        self.declare_parameter("room_x_min", DEFAULT_ROOM[0][0])
        self.declare_parameter("room_y_min", DEFAULT_ROOM[0][1])
        self.declare_parameter("room_x_max", DEFAULT_ROOM[1][0])
        self.declare_parameter("room_y_max", DEFAULT_ROOM[1][1])

        seed = int(self.get_parameter("seed").value)
        self.rng = random.Random(seed)
        self.room = (
            (float(self.get_parameter("room_x_min").value),
             float(self.get_parameter("room_y_min").value)),
            (float(self.get_parameter("room_x_max").value),
             float(self.get_parameter("room_y_max").value)),
        )
        self.fn_rate = float(self.get_parameter("fn_rate").value)
        self.fp_rate = float(self.get_parameter("fp_rate").value)
        self.pose_sigma = float(self.get_parameter("pose_sigma").value)
        self.tag_flip_rate = float(self.get_parameter("tag_flip_rate").value)
        self.fp_prefix = str(self.get_parameter("fp_prefix").value)

        self.n_in = 0
        self.n_out = 0
        self.n_fn = 0
        self.n_fp = 0

        self.pub = self.create_publisher(
            String, self.get_parameter("output_topic").value, 10)
        self.create_subscription(
            String, self.get_parameter("input_topic").value,
            self._on_event, 10)
        self.get_logger().info(
            f"perception injector: fn={self.fn_rate} fp={self.fp_rate} "
            f"pose_sigma={self.pose_sigma} tag_flip={self.tag_flip_rate} "
            f"seed={seed}")

    def _on_event(self, msg):
        try:
            ev = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning(f"非 JSON 事件，忽略: {msg.data[:80]}")
            return
        self.n_in += 1
        out = corrupt_event(
            ev, self.rng,
            fn_rate=self.fn_rate, fp_rate=self.fp_rate,
            pose_sigma=self.pose_sigma, tag_flip_rate=self.tag_flip_rate,
            room_bounds=self.room, fp_prefix=self.fp_prefix)
        if not out:
            self.n_fn += 1
            self.get_logger().warning(
                f"FN 漏检: {ev.get('action')} {ev.get('name')} "
                f"(fn_rate={self.fn_rate})")
            return
        for i, e in enumerate(out):
            if e.get("perception_error", {}).get("false_positive"):
                self.n_fp += 1
            self.pub.publish(String(data=json.dumps(e, ensure_ascii=False)))
            self.n_out += 1
            if i > 0:
                self.get_logger().info(f"FP 误检: {e['name']} @ {e['pose'][:2]}")
        if self.n_in % 5 == 0:
            self.get_logger().info(
                f"injector stats: in={self.n_in} out={self.n_out} "
                f"fn={self.n_fn} fp={self.n_fp}")


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionErrorInjector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
