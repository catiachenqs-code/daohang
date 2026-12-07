"""同步 SLAM 启动：slam_toolbox 的 sync_slam_toolbox_node（mapping 模式）+ 可选 RViz。

与 ranger_mini_v3_nav2/launch/slam.launch.py 的区别：用同步节点和新配置
slam_toolbox_sync.yaml；那边的文件不动。

前置：/scan、odom->base_link、雷达静态 TF 已就绪（仿真由 laboratory_sim.launch.py 提供）。
⚠ 本节点发布 map->odom。不要和 AMCL 同时运行；若必须并存，AMCL 的 tf_broadcast 要设 false，
  否则两个发布者同时发 map->odom。

用法：
  ros2 launch ranger_mini_v3_slam slam_sync.launch.py                    # 仿真
  ros2 launch ranger_mini_v3_slam slam_sync.launch.py use_sim_time:=false # 实车/无 /clock
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('ranger_mini_v3_slam')
    default_params = os.path.join(pkg, 'config', 'slam_toolbox_sync.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')

    slam = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',          # 必须叫 slam_toolbox：yaml 顶层键与 /slam_toolbox/* 服务都按它
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {'use_sim_time': ParameterValue(use_sim_time, value_type=bool)},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='仿真 true；实车或没有 /clock 时设 false'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='slam_toolbox 参数文件'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='是否启动 RViz（无显示器的服务器保持 false）'),
        slam,
        rviz,
    ])
