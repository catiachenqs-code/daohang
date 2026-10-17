"""Nav2 导航启动：定位（map_server+AMCL）+ 导航（控制器/规划器/恢复）+ 底盘转换。

按交接 README 第 5 节的约定，本 launch 额外负责启动
ranger_mini_v3_gazebo 的 cmd_vel_to_joints.py——仿真 launch 故意不自动
启动它，控制链为：Nav2 -> /cmd_vel -> cmd_vel_to_joints -> 四轮转向/轮速。
启动本文件前必须关掉 ws_controller 等遥控节点（同一时间只允许一套控制入口）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ranger_mini_v3_nav2')
    bringup = get_package_share_directory('nav2_bringup')

    params_file = os.path.join(pkg, 'config', 'nav2_params.yaml')
    default_map = os.path.join(pkg, 'maps', 'lab.yaml')
    rviz_config = os.path.join(bringup, 'rviz', 'nav2_default_view.rviz')

    map_yaml = LaunchConfiguration('map')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
        }.items(),
    )

    # 仿真故意不自动启动的底盘速度转换器——导航链必备（交接 README 第 5 节）。
    # speed_limiter:=true 时插入 cmd_vel_speed_limiter：Nav2 -> /cmd_vel
    # -> /cmd_vel_scaled -> cmd_vel_to_joints；默认 false 保持旧行为不变。
    use_limiter = LaunchConfiguration('speed_limiter')
    limiter = Node(
        package='ranger_mini_v3_navigation',
        executable='cmd_vel_speed_limiter',
        name='cmd_vel_speed_limiter',
        output='screen',
        condition=IfCondition(use_limiter),
        parameters=[{'use_sim_time': True}],
    )
    cmd_vel_to_joints_direct = Node(
        package='ranger_mini_v3_gazebo',
        executable='cmd_vel_to_joints.py',
        name='cmd_vel_to_joints',
        output='screen',
        condition=UnlessCondition(use_limiter),
    )
    cmd_vel_to_joints_limited = Node(
        package='ranger_mini_v3_gazebo',
        executable='cmd_vel_to_joints.py',
        name='cmd_vel_to_joints',
        output='screen',
        condition=IfCondition(use_limiter),
        remappings=[('/cmd_vel', '/cmd_vel_scaled')],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='地图 YAML（先 slam.launch.py 建图保存到 maps/）'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否启动 RViz（Nav2 默认视图，含初始位姿工具）'),
        DeclareLaunchArgument(
            'speed_limiter', default_value='false',
            description='true = 在 /cmd_vel 与底盘之间插入速度限幅节点'
                        '（corridor 降速实验用）'),
        localization,
        navigation,
        limiter,
        cmd_vel_to_joints_direct,
        cmd_vel_to_joints_limited,
        rviz,
    ])
