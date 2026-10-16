"""W2 中档：slam_toolbox lifelong 续建启动。

用途：实验中持续更新底图——料堆出现/消失后底图自动刷新。
与 slam.launch.py 的区别：用 lifelong 配置（mode: lifelong），
从已有地图加载继续建，而不是从零开始。

前置：上游的 laboratory_sim.launch.py 已在跑。
用法：ros2 launch ranger_mini_v3_nav2 slam_lifelong.launch.py rviz:=false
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
    slam_params = os.path.join(pkg, 'config', 'slam_toolbox_lifelong.yaml')

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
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
            'rviz', default_value='false',
            description='是否启动 RViz'),
        slam,
        rviz,
    ])
