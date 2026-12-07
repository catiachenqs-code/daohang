"""方案 B 独立安全 Nav2 启动（不改 ranger_mini_v3_nav2 指纹包）。

统一速度链（全部经过 collision_monitor 兜底后再输出到 /cmd_vel）：
  controller_server --(cmd_vel_nav)--> velocity_smoother --(cmd_vel_raw)--┐
  behavior_server -----------------------------------------(cmd_vel_raw)--┼--> collision_monitor --> /cmd_vel --> cmd_vel_to_joints(_omni)
  docking_node (docking_l2.yaml) --------------------------(cmd_vel_raw)--┘

并按顺序叠加 nav2_params.yaml + nav2_3d_costmap_overlay.yaml，让 D435 三维点云
(/depth/points) 进入 local_costmap 的 obstacle_layer_3d（覆盖悬空平放网片与收起机械臂包络）。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    sim_ext_dir = get_package_share_directory('ranger_mini_v3_sim_ext')
    nav2_pkg_dir = get_package_share_directory('ranger_mini_v3_nav2')
    bringup_dir = get_package_share_directory('nav2_bringup')

    default_map = os.path.join(nav2_pkg_dir, 'maps', 'lab.yaml')
    default_params = os.path.join(nav2_pkg_dir, 'config', 'nav2_params.yaml')
    default_overlay = os.path.join(sim_ext_dir, 'config', 'nav2_3d_costmap_overlay.yaml')
    default_cm_params = os.path.join(sim_ext_dir, 'config', 'collision_monitor_params.yaml')
    rviz_config = os.path.join(bringup_dir, 'rviz', 'nav2_default_view.rviz')

    namespace = LaunchConfiguration('namespace')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    overlay_params_file = LaunchConfiguration('overlay_params_file')
    cm_params_file = LaunchConfiguration('collision_monitor_params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    enable_3d_costmap = LaunchConfiguration('enable_3d_costmap')
    start_depth_points = LaunchConfiguration('start_depth_points')
    start_base_converter = LaunchConfiguration('start_base_converter')
    use_omni_base = LaunchConfiguration('use_omni_base')
    use_rviz = LaunchConfiguration('rviz')
    log_level = LaunchConfiguration('log_level')

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    configured_nav2_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites={'use_sim_time': use_sim_time, 'autostart': autostart},
            convert_types=True,
        ),
        allow_substs=True,
    )

    configured_3d_overlay = ParameterFile(
        RewrittenYaml(
            source_file=overlay_params_file,
            root_key=namespace,
            param_rewrites={'enabled': enable_3d_costmap},
            convert_types=True,
        ),
        allow_substs=True,
    )

    configured_cm_params = ParameterFile(
        RewrittenYaml(
            source_file=cm_params_file,
            root_key=namespace,
            param_rewrites={'use_sim_time': use_sim_time},
            convert_types=True,
        ),
        allow_substs=True,
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, 'launch', 'localization_launch.py')),
        launch_arguments={
            'namespace': namespace,
            'map': map_yaml,
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'params_file': params_file,
        }.items(),
    )

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ]

    navigation_nodes = GroupAction([
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[configured_nav2_params, configured_3d_overlay],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings + [('cmd_vel', 'cmd_vel_nav')],
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            output='screen',
            parameters=[configured_nav2_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[configured_nav2_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[configured_nav2_params],
            arguments=['--ros-args', '--log-level', log_level],
            # 恢复行为（Spin/BackUp）也必须经过 collision_monitor 兜底
            remappings=remappings + [('cmd_vel', 'cmd_vel_raw')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[configured_nav2_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[configured_nav2_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[configured_nav2_params],
            arguments=['--ros-args', '--log-level', log_level],
            # B1 修复：velocity_smoother 输出改到 cmd_vel_raw，再进 collision_monitor -> /cmd_vel
            remappings=remappings + [
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', 'cmd_vel_raw'),
            ],
        ),
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=[configured_cm_params],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': autostart},
                {'node_names': lifecycle_nodes},
            ],
        ),
    ])

    depth_points = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(sim_ext_dir, 'launch', 'depth_points.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
        condition=IfCondition(start_depth_points),
    )

    base_converter_diff = Node(
        package='ranger_mini_v3_gazebo',
        executable='cmd_vel_to_joints.py',
        name='cmd_vel_to_joints',
        output='screen',
        condition=IfCondition(
            PythonExpression([
                "'", start_base_converter, "' == 'true' and '",
                use_omni_base, "' != 'true'"
            ])
        ),
    )

    base_converter_omni = Node(
        package='ranger_mini_v3_sim_ext',
        executable='cmd_vel_to_joints_omni',
        name='cmd_vel_to_joints_omni',
        output='screen',
        parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}],
        condition=IfCondition(
            PythonExpression([
                "'", start_base_converter, "' == 'true' and '",
                use_omni_base, "' == 'true'"
            ])
        ),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('overlay_params_file', default_value=default_overlay),
        DeclareLaunchArgument('collision_monitor_params_file', default_value=default_cm_params),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('enable_3d_costmap', default_value='true'),
        DeclareLaunchArgument('start_depth_points', default_value='true'),
        DeclareLaunchArgument('start_base_converter', default_value='true'),
        DeclareLaunchArgument('use_omni_base', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        localization,
        navigation_nodes,
        depth_points,
        base_converter_diff,
        base_converter_omni,
        rviz,
    ])
