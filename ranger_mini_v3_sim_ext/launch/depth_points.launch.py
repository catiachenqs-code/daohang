"""将仿真 D435 /depth/image_raw + /depth/camera_info 转为 d435_link 下的 /depth/points。"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    output_frame = LaunchConfiguration("output_frame")
    decimation = LaunchConfiguration("decimation")

    node = Node(
        package="ranger_mini_v3_sim_ext",
        executable="depth_to_points",
        name="d435_point_cloud_xyz",
        output="screen",
        parameters=[
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "output_frame": output_frame,
                "decimation": ParameterValue(decimation, value_type=int),
            }
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("output_frame", default_value="d435_link"),
        DeclareLaunchArgument("decimation", default_value="1"),
        node,
    ])
