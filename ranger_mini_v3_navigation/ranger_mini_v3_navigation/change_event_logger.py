#!/usr/bin/env python3
"""Change event logger: 订阅 /navigation/change_event，落盘为数据集标注。

输出（output_dir 下）：
  <UTC时间戳>_<scenario_id>.jsonl   —— 每行一个事件（JSON，与话题负载一致）
  <UTC时间戳>_<scenario_id>.summary.yaml —— 汇总（事件数、成败、动作分布）

该日志与 rosbag 同步录制时，即为"变化前后配对工地导航数据集"的标注原料
（方向笔记定的 schema：何时 / 何地 / 动了什么 / 结果）。
"""
import json
import time
from pathlib import Path

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import String


class ChangeEventLogger(Node):

    def __init__(self):
        super().__init__("change_event_logger")
        self.declare_parameter("event_topic", "/navigation/change_event")
        self.declare_parameter("gt_topic", "")
        self.declare_parameter(
            "output_dir",
            str(Path.home() / "ranger_nav_change_logs"))

        self.output_dir = Path(self.get_parameter("output_dir").value).expanduser()
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.records = []
        self.scenario_id = "unknown"
        self._fh = None
        self._fh_path = None

        self.create_subscription(
            String, self.get_parameter("event_topic").value,
            lambda msg: self._on_event(msg, "perceived"), 10)
        gt_topic = str(self.get_parameter("gt_topic").value)
        if gt_topic:
            self.create_subscription(
                String, gt_topic,
                lambda msg: self._on_event(msg, "gt"), 10)
        self.get_logger().info(
            f"change event logger -> {self.output_dir} "
            f"(event={self.get_parameter('event_topic').value}, gt={gt_topic or '-'})")

    # ------------------------------------------------------------------ io
    def _ensure_file(self, scenario_id):
        if self._fh is not None and self.scenario_id == scenario_id:
            return
        if self._fh is not None:
            self._fh.close()
            self._write_summary()
        self.scenario_id = scenario_id
        stamp = time.strftime("%Y%m%d_%H%M%S", time.gmtime())
        self._fh_path = self.output_dir / f"{stamp}_{scenario_id}.jsonl"
        self._fh = open(self._fh_path, "a", encoding="utf-8")
        self.records = []
        self.get_logger().info(f"新剧本会话 -> {self._fh_path.name}")

    def _on_event(self, msg, source="perceived"):
        try:
            ev = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning(f"非 JSON 事件，忽略: {msg.data[:80]}")
            return
        self._ensure_file(str(ev.get("scenario", "unknown")))
        ev["wall_time"] = time.time()
        ev["source"] = source
        self.records.append(ev)
        self._fh.write(json.dumps(ev, ensure_ascii=False) + "\n")
        self._fh.flush()

    def _write_summary(self):
        if not self.records:
            return
        n_ok = sum(1 for r in self.records if r.get("result") == "ok")
        by_action = {}
        by_source = {}
        for r in self.records:
            by_action[r.get("action", "?")] = by_action.get(r.get("action", "?"), 0) + 1
            by_source[r.get("source", "?")] = by_source.get(r.get("source", "?"), 0) + 1
        summary = {
            "scenario": self.scenario_id,
            "n_events": len(self.records),
            "n_ok": n_ok,
            "n_failed": len(self.records) - n_ok,
            "by_action": by_action,
            "by_source": by_source,
            "t_first_planned": self.records[0].get("planned_t"),
            "t_last_exec": self.records[-1].get("exec_t"),
            "log_file": self._fh_path.name if self._fh_path else None,
        }
        path = self.output_dir / f"{self._fh_path.stem}.summary.yaml"
        with open(path, "w", encoding="utf-8") as f:
            yaml.safe_dump(summary, f, allow_unicode=True, sort_keys=False)
        self.get_logger().info(f"summary -> {path.name}")

    def close(self):
        if self._fh is not None:
            self._fh.close()
            self._write_summary()


def main(args=None):
    rclpy.init(args=args)
    node = ChangeEventLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
