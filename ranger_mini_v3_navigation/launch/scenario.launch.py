import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("ranger_mini_v3_navigation")

    scenario_arg = DeclareLaunchArgument(
        "scenario_file",
        default_value=os.path.join(pkg_share, "scenarios", "pile_light.yaml"),
        description="变化剧本 YAML（绝对路径，或先改此默认值）")
    dry_run_arg = DeclareLaunchArgument(
        "dry_run", default_value="false",
        description="true = 只校验剧本并打印计划，不执行")
    output_dir_arg = DeclareLaunchArgument(
        "output_dir", default_value=os.path.join(
            os.path.expanduser("~"), "ranger_nav_change_logs"),
        description="事件日志输出目录")
    world_arg = DeclareLaunchArgument(
        "world", default_value="laboratory",
        description="Gazebo world 名称（与 laboratory.sdf 的 <world name> 一致）")

    scenario_runner = Node(
        package="ranger_mini_v3_navigation",
        executable="scenario_runner",
        name="scenario_runner",
        output="screen",
        parameters=[{
            "scenario_file": LaunchConfiguration("scenario_file"),
            "world": LaunchConfiguration("world"),
            "dry_run": LaunchConfiguration("dry_run"),
            "use_sim_time": True,
        }],
    )

    change_event_logger = Node(
        package="ranger_mini_v3_navigation",
        executable="change_event_logger",
        name="change_event_logger",
        output="screen",
        parameters=[{
            "output_dir": LaunchConfiguration("output_dir"),
            "use_sim_time": True,
        }],
    )

    return LaunchDescription([
        scenario_arg, dry_run_arg, output_dir_arg, world_arg,
        change_event_logger,
        scenario_runner,
    ])
