"""变化注入 + 事件记录（+ 可选感知误差注入）的一键 launch。

默认拓扑（无误差）：
  scenario_runner --/navigation/change_event--> change_event_logger

开启 inject_errors:=true 后：
  scenario_runner --/navigation/change_event_gt--> perception_error_injector
      --/navigation/change_event--> logger（同时订阅 gt，日志里用 source 区分）
"""
import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory("ranger_mini_v3_navigation")

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    scenario_file = arg("scenario_file") or os.path.join(
        pkg_share, "scenarios", "pile_light.yaml")
    world = arg("world") or "laboratory"
    dry_run = _as_bool(arg("dry_run"))
    output_dir = arg("output_dir")
    event_topic = arg("event_topic") or "/navigation/change_event"
    gt_topic = arg("gt_topic") or "/navigation/change_event_gt"
    inject = _as_bool(arg("inject_errors"))

    runner_topic = gt_topic if inject else event_topic

    common = {"use_sim_time": True}
    nodes = []

    logger_params = dict(common)
    logger_params.update({
        "output_dir": output_dir,
        "event_topic": event_topic,
        "gt_topic": gt_topic if inject else "",
    })
    nodes.append(Node(
        package="ranger_mini_v3_navigation",
        executable="change_event_logger",
        name="change_event_logger",
        output="screen",
        parameters=[logger_params],
    ))

    if inject:
        nodes.append(Node(
            package="ranger_mini_v3_navigation",
            executable="perception_error_injector",
            name="perception_error_injector",
            output="screen",
            parameters=[dict(common, **{
                "input_topic": gt_topic,
                "output_topic": event_topic,
                "fn_rate": float(arg("fn_rate")),
                "fp_rate": float(arg("fp_rate")),
                "pose_sigma": float(arg("pose_sigma")),
                "tag_flip_rate": float(arg("tag_flip_rate")),
                "seed": int(arg("seed")),
            })],
        ))

    nodes.append(Node(
        package="ranger_mini_v3_navigation",
        executable="scenario_runner",
        name="scenario_runner",
        output="screen",
        parameters=[dict(common, **{
            "scenario_file": scenario_file,
            "world": world,
            "dry_run": dry_run,
            "event_topic": runner_topic,
        })],
    ))
    return nodes


def generate_launch_description():
    pkg_share = get_package_share_directory("ranger_mini_v3_navigation")
    return LaunchDescription([
        DeclareLaunchArgument(
            "scenario_file",
            default_value=os.path.join(pkg_share, "scenarios", "pile_light.yaml"),
            description="变化剧本 YAML（绝对路径）"),
        DeclareLaunchArgument(
            "dry_run", default_value="false",
            description="true = 只校验剧本并打印计划，不执行"),
        DeclareLaunchArgument(
            "output_dir",
            default_value=os.path.join(
                os.path.expanduser("~"), "ranger_nav_change_logs"),
            description="事件日志输出目录"),
        DeclareLaunchArgument(
            "world", default_value="laboratory",
            description="Gazebo world 名称"),
        DeclareLaunchArgument(
            "event_topic", default_value="/navigation/change_event",
            description="下游（patcher/logger）看到的感知事件话题"),
        DeclareLaunchArgument(
            "gt_topic", default_value="/navigation/change_event_gt",
            description="真值事件话题（inject_errors 时 runner 写这里）"),
        DeclareLaunchArgument(
            "inject_errors", default_value="false",
            description="true = 在 gt -> 感知事件之间注入 FN/FP/pose/tag 错误"),
        DeclareLaunchArgument("fn_rate", default_value="0.0"),
        DeclareLaunchArgument("fp_rate", default_value="0.0"),
        DeclareLaunchArgument("pose_sigma", default_value="0.0"),
        DeclareLaunchArgument("tag_flip_rate", default_value="0.0"),
        DeclareLaunchArgument("seed", default_value="7"),
        OpaqueFunction(function=_launch_setup),
    ])
