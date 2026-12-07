"""支持自定义 SDF world 与出生位姿的实验室仿真启动文件（不改上游 ranger_mini_v3_gazebo）。

只读复用 ranger_mini_v3_gazebo 的传感器桥接、控制器配置与 URDF，支持通过 world_file 参数切换：
  - 默认：ranger_mini_v3_gazebo/worlds/laboratory.sdf
  - 新款矮台车：ranger_mini_v3_sim_ext/worlds/laboratory_rebar_table.sdf
  - 缩进角墩防撞：ranger_mini_v3_sim_ext/worlds/laboratory_recessed_supports.sdf
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    LogInfo,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.substitutions import (
    Command,
    EnvironmentVariable,
    FindExecutable,
    LaunchConfiguration,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_description = get_package_share_directory('ranger_mini_v3_description')
    pkg_gazebo = get_package_share_directory('ranger_mini_v3_gazebo')
    pkg_rokae = get_package_share_directory('rokae_description')
    pkg_sim_ext = get_package_share_directory('ranger_mini_v3_sim_ext')

    default_world = os.path.join(pkg_gazebo, 'worlds', 'laboratory.sdf')
    bridge_config = os.path.join(pkg_gazebo, 'config', 'sensor_bridge_laboratory.yaml')
    controller_config = os.path.join(pkg_gazebo, 'config', 'gazebo_controllers.yaml')
    rviz_config = os.path.join(pkg_gazebo, 'config', 'sensor_view.rviz')
    xacro_file = os.path.join(pkg_description, 'urdf', 'ranger_mini_v3_with_arm.xacro')

    world_file = LaunchConfiguration('world_file')
    start_sensor_rviz = LaunchConfiguration('start_sensor_rviz')
    start_gazebo_gui = LaunchConfiguration('start_gazebo_gui')
    enable_cameras = LaunchConfiguration('enable_cameras')
    slim_cameras = LaunchConfiguration('slim_cameras')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')
    spawn_yaw = LaunchConfiguration('spawn_yaw')

    resource_path = os.pathsep.join([
        os.path.dirname(pkg_description),
        os.path.dirname(pkg_rokae),
        os.path.dirname(pkg_gazebo),
        os.path.join(pkg_gazebo, 'worlds'),
        os.path.join(pkg_gazebo, 'models'),
        os.path.join(pkg_sim_ext, 'worlds'),
    ])

    robot_description = ParameterValue(
        Command([
            FindExecutable(name='xacro'), ' ', xacro_file,
            ' enable_cameras:=', enable_cameras,
        ]),
        value_type=str,
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    install_prefix = os.path.dirname(os.path.dirname(pkg_gazebo))
    supervisor = os.path.join(
        install_prefix,
        'lib',
        'ranger_mini_v3_gazebo',
        'simulation_supervisor.py',
    )
    gazebo = ExecuteProcess(
        cmd=[supervisor, world_file, '--gui', start_gazebo_gui],
        output='screen',
        on_exit=Shutdown(reason='Gazebo supervisor exited'),
    )

    urdf_path = '/tmp/ranger_mini_v3_laboratory.urdf'
    slim_py = (
        "import subprocess, sys, xml.etree.ElementTree as ET; "
        "xacro_bin, out_f, xacro_f, en_cam, slim = sys.argv[1:6]; "
        "subprocess.run([xacro_bin, '-o', out_f, xacro_f, f'enable_cameras:={en_cam}'], check=True); "
        "tree = ET.parse(out_f); root = tree.getroot();\n"
        "if slim.lower() == 'true':\n"
        "    for gz in root.findall('gazebo'):\n"
        "        for s in list(gz.findall('sensor')):\n"
        "            nm = s.attrib.get('name', '')\n"
        "            if nm in ('d435_color', 'tool_camera_color', 'tool_camera_depth'):\n"
        "                gz.remove(s)\n"
        "            elif nm == 'd435_depth':\n"
        "                ur = s.find('update_rate')\n"
        "                if ur is not None: ur.text = '6'\n"
        "                w = s.find('./camera/image/width')\n"
        "                h = s.find('./camera/image/height')\n"
        "                if w is not None: w.text = '160'\n"
        "                if h is not None: h.text = '120'\n"
        "tree.write(out_f, encoding='utf-8', xml_declaration=True)"
    )
    generate_urdf = ExecuteProcess(
        cmd=[
            'python3', '-c', slim_py,
            FindExecutable(name='xacro'),
            urdf_path,
            xacro_file,
            enable_cameras,
            slim_cameras,
        ],
        output='screen',
    )
    spawn_robot = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'ros_gz_sim', 'create',
            '-file', urdf_path,
            '-name', 'ranger_mini_v3',
            '-allow_renaming', 'false',
            '-world', 'laboratory',
            '-x', spawn_x, '-y', spawn_y, '-z', spawn_z, '-Y', spawn_yaw,
        ],
        output='screen',
    )
    controllers = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=[
            'joint_state_broadcaster',
            'steering_position_controller',
            'arm_group_controller',
            '--param-file', controller_config,
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '120',
            '--activate-as-group',
        ],
    )
    spawn_after_urdf = RegisterEventHandler(
        OnProcessExit(target_action=generate_urdf, on_exit=[spawn_robot]))
    controllers_after_spawn = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[controllers]))

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        output='screen',
        arguments=['/world/laboratory/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        remappings=[('/world/laboratory/clock', '/clock')],
    )
    sensor_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='sensor_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )
    scan_republisher = Node(
        package='ranger_mini_v3_gazebo',
        executable='scan_republisher.py',
        name='scan_republisher',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    ground_truth_odom = Node(
        package='ranger_mini_v3_gazebo',
        executable='ground_truth_odom.py',
        name='ground_truth_odom',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    depth_colorizer = Node(
        package='ranger_mini_v3_gazebo',
        executable='depth_colorizer.py',
        name='tool_depth_colorizer',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(enable_cameras),
    )
    sensor_rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='sensor_rviz',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(start_sensor_rviz),
    )

    bringup = GroupAction([
        robot_state_publisher,
        generate_urdf,
        spawn_after_urdf,
        controllers_after_spawn,
        clock_bridge,
        sensor_bridge,
        scan_republisher,
        ground_truth_odom,
        depth_colorizer,
        sensor_rviz,
    ])

    def start_when_gazebo_is_ready(event):
        if b'SIMULATION_GUARD_READY' in event.text:
            return [LogInfo(msg='Gazebo ready; starting laboratory nodes.'),
                    bringup]
        return []

    guarded_bringup = RegisterEventHandler(OnProcessIO(
        target_action=gazebo,
        on_stdout=start_when_gazebo_is_ready,
    ))

    return LaunchDescription([
        DeclareLaunchArgument('world_file', default_value=default_world),
        DeclareLaunchArgument('start_sensor_rviz', default_value='false'),
        DeclareLaunchArgument('start_gazebo_gui', default_value='false'),
        DeclareLaunchArgument('enable_cameras', default_value='true'),
        DeclareLaunchArgument('slim_cameras', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='2.3'),
        DeclareLaunchArgument('spawn_y', default_value='2.4'),
        DeclareLaunchArgument('spawn_z', default_value='0.32'),
        DeclareLaunchArgument('spawn_yaw', default_value='1.5708'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', [
            resource_path,
            os.pathsep,
            EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
        ]),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', [
            resource_path,
            os.pathsep,
            EnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', default_value=''),
        ]),
        SetEnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', [
            '/opt/ros/humble/lib',
            os.pathsep,
            EnvironmentVariable('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', default_value=''),
        ]),
        SetEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', [
            '/opt/ros/humble/lib',
            os.pathsep,
            EnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', default_value=''),
        ]),
        gazebo,
        guarded_bringup,
    ])
