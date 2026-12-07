"""启动 docking_node 并加载 config/docking.yaml。"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("ranger_mini_v3_docking")
    default_params = os.path.join(share, "config", "docking.yaml")

    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file", default_value=default_params,
            description="docking_node 参数文件"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="实车无 /clock 时设为 false"),
        Node(
            package="ranger_mini_v3_docking",
            executable="docking_node",
            name="docking_node",
            output="screen",
            parameters=[params_file, {
                "use_sim_time": ParameterValue(
                    use_sim_time, value_type=bool)}],
        ),
    ])
