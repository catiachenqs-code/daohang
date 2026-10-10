"""SLAM 建图启动：slam_toolbox（在线异步）+ 可选 RViz。

前置：上游的 laboratory_sim.launch.py 已在跑（/scan、/odom、TF 就绪），
且没有别的节点在发 /cmd_vel（遥控器与建图可共存，但与 Nav2 不行）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ranger_mini_v3_nav2')
    slam_params = os.path.join(pkg, 'config', 'slam_toolbox.yaml')

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',   # Humble 包内实 executable 名（online_async 是新版叫法）
        name='slam_toolbox',
        output='screen',
        parameters=[slam_params],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否启动 RViz（建图时看地图/激光/TF）'),
        slam,
        rviz,
    ])
