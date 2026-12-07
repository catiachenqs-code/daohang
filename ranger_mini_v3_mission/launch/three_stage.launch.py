#!/usr/bin/env python3
"""三段闭环真模块链路：mock_taskmap + stationplan_node + docking_node + mission_manager。

真模块来自并行开发的 ranger_mini_v3_stationplan / ranger_mini_v3_docking，
可执行名分别为 stationplan_node / docking_node。本轮不测，仅提供联调用 launch。
启动：
  ros2 launch ranger_mini_v3_mission three_stage.launch.py autostart:=true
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
                [package_share, 'config', 'real_stack_params.yaml']),
            description='任务层参数文件'),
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
        # S2 真模块（并行开发中，可执行名 stationplan_node）。
        Node(
            package='ranger_mini_v3_stationplan',
            executable='stationplan_node',
            name='stationplan_node',
            output='screen'),
        # S3 真模块（并行开发中，可执行名 docking_node）。
        Node(
            package='ranger_mini_v3_docking',
            executable='docking_node',
            name='docking_node',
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
