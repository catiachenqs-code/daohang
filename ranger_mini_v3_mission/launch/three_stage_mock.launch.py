#!/usr/bin/env python3
"""三段闭环全 mock 链路：mock_taskmap + mock_planner + mock_docker + mission_manager。

不依赖 Gazebo / Nav2，可直接在纯 ROS 2 环境里起链路。
启动：
  ros2 launch ranger_mini_v3_mission three_stage_mock.launch.py
  ros2 launch ranger_mini_v3_mission three_stage_mock.launch.py \
      config_file:=/path/to/synthetic_grid_example.yaml autostart:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare('ranger_mini_v3_mission')

    config_file = LaunchConfiguration('config_file')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')

    arguments = [
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution(
                [package_share, 'config', 'destination_example.yaml']),
            description='任务地图 YAML（TaskMap 数据，不是节点参数文件）'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [package_share, 'config', 'mock_stack_params.yaml']),
            description='mock 节点参数文件'),
        DeclareLaunchArgument(
            'autostart', default_value='false',
            description='mission_manager 启动后是否自动开始任务'),
    ]

    nodes = [
        Node(
            package='ranger_mini_v3_mission',
            executable='mock_taskmap',
            name='mock_taskmap',
            parameters=[params_file, {'config_file': config_file}],
            output='screen'),
        Node(
            package='ranger_mini_v3_mission',
            executable='mock_planner',
            name='mock_planner',
            parameters=[params_file],
            output='screen'),
        Node(
            package='ranger_mini_v3_mission',
            executable='mock_docker',
            name='mock_docker',
            parameters=[params_file],
            output='screen'),
        Node(
            package='ranger_mini_v3_mission',
            executable='mission_manager',
            name='mission_manager',
            parameters=[params_file, {
                'autostart': ParameterValue(autostart, value_type=bool)}],
            output='screen'),
    ]

    return LaunchDescription(arguments + nodes)
