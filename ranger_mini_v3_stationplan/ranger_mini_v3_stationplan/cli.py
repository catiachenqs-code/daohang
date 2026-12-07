"""离线 CLI：读 TaskMap YAML + 机器人位姿，打印 StationPlan。

不启动 ROS，方便检查算法结果：

    python3 -m ranger_mini_v3_stationplan.cli \
        --taskmap demo.yaml --robot 0 0 0

TaskMap YAML 的最小格式（字段与接口包 TaskMap 对应）::

    map_id: demo
    frame_id: map
    destination: {x: 2.0, y: 0.0, z: 0.6}
    nodes:                      # 可省略/为空：目的地当唯一目标
      - {id: 1, x: 2.0, y: 0.3, z: 0.6}
"""
import argparse
import sys
from pathlib import Path

import yaml

from .candidates import Target
from .config import params_from_mapping
from .geometry import Pose2D, normalize_angle
from .occupancy import from_map_yaml
from .planner import TaskSpec, plan_stations


def _xyz(value, default=(0.0, 0.0, 0.0)):
    """兼容 {x,y,z} 与 [x,y,z] 两种写法。"""
    if value is None:
        return default
    if isinstance(value, dict):
        return (float(value.get("x", 0.0)),
                float(value.get("y", 0.0)),
                float(value.get("z", 0.0)))
    seq = list(value)
    return tuple(float(v) for v in seq[:3])


def task_from_mapping(data):
    """YAML 映射 -> TaskSpec。"""
    def _node_xyz(n):
        # 平铺 {x,y,z}，或与任务层 TaskMap YAML 一致的 position: {x,y,z}
        if "position" in n:
            return _xyz(n["position"])
        return (float(n["x"]), float(n["y"]), float(n.get("z", 0.0)))

    nodes = tuple(
        Target(int(n["id"]), *_node_xyz(n))
        for n in (data.get("nodes") or []))
    destination = data.get("destination") or {}
    if isinstance(destination, dict):
        yaw = float(destination.get("yaw", 0.0))
    else:
        yaw = 0.0
    return TaskSpec(
        map_id=str(data.get("map_id", "")),
        frame_id=str(data.get("frame_id", "map")),
        destination=_xyz(destination),
        nodes=nodes,
        destination_yaw=yaw,
        extent=_xyz(data.get("extent")),
    )


def load_config(path):
    """读 stationplan.yaml；接受平铺或 stationplan_node.ros__parameters 结构。"""
    if path is None:
        default = Path(__file__).resolve().parent.parent / "config" / "stationplan.yaml"
        if not default.is_file():
            return {}
        path = default
    with open(path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    if "stationplan_node" in data:
        data = data["stationplan_node"] or {}
    if "ros__parameters" in data:
        data = data["ros__parameters"] or {}
    return data


def format_plan(result):
    """人读的计划文本。"""
    lines = [
        "success: %s" % result.ok,
        "message: %s" % result.message,
        "map_id: %s  frame: %s  strategy: %s"
        % (result.map_id, result.frame_id, result.strategy),
        "coverage: %.3f  total_travel_m: %.3f  uncovered: %s"
        % (result.coverage, result.total_travel_m,
           list(result.uncovered_node_ids)),
    ]
    for s in result.stations:
        lines.append(
            "station %d: nominal=(%.3f, %.3f, yaw=%.3f) "
            "tol=(%.3f, %.3f) staging=(%.3f, %.3f, yaw=%.3f) "
            "nodes=%s coverage=%.3f utility=%.3f"
            % (s.id, s.x, s.y, s.yaw, s.tol_xy, s.tol_yaw,
               s.staging_x, s.staging_y, s.staging_yaw,
               list(s.node_ids), s.coverage, s.utility))
    return "\n".join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="离线打印 Ranger Mini V3 停靠站位计划（不启动 ROS）")
    parser.add_argument("--taskmap", required=True, help="TaskMap YAML 路径")
    parser.add_argument("--robot", nargs=3, type=float,
                        metavar=("X", "Y", "YAW"), required=True,
                        help="机器人当前位姿（与 TaskMap 同系）")
    parser.add_argument("--config", default=None,
                        help="stationplan.yaml 路径；缺省用包内 config")
    parser.add_argument("--map-yaml", default=None,
                        help="map_server 风格地图 yaml（如 nav2/maps/lab.yaml）；"
                             "给定时按真实栅格检查足迹与目的地")
    args = parser.parse_args(argv)

    with open(args.taskmap, "r", encoding="utf-8") as f:
        task_data = yaml.safe_load(f) or {}
    task = task_from_mapping(task_data)
    robot = Pose2D(args.robot[0], args.robot[1],
                   normalize_angle(args.robot[2]))

    reach, params = params_from_mapping(load_config(args.config))
    occupancy = None
    if args.map_yaml:
        occupancy = from_map_yaml(
            args.map_yaml,
            half_length=params.candidate.half_length,
            half_width=params.candidate.half_width)
    result = plan_stations(task, robot, reach, params, occupancy)
    print(format_plan(result))
    return 0 if result.ok else 1


if __name__ == "__main__":
    sys.exit(main())
