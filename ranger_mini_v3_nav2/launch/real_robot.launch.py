"""实车导航启动（阶段 E/F）：定位+导航+点云转激光+可选三档联动。

职责边界（与出厂栈分工，2026-10-28 实车计划）：
  出厂 ~/agilex_ws 负责：底盘 CAN（setup_can2usb.bash + ranger_bringup）、
  雷达（open_rslidar.launch.py）、Cartographer 建图。
  本 launch 负责：雷达到 base_link 静态 TF、16 线点云→/scan 切片转换、
  map_server+AMCL+Nav2（nav2_params_real.yaml）、可选 limiter/patcher。

上车启动顺序：
  1. Orin: ./setup_can2usb.bash && candump can2 确认有数据
  2. Orin: ros2 launch ranger_bringup open_rslidar.launch.py（先摘雷达保护罩）
  3. Orin: 底盘驱动（阶段 E 默认收 /cmd_vel；
     阶段 F speed_limiter:=true 时改收 /cmd_vel_scaled：
     ros2 launch <底盘launch> --ros-args -r /cmd_vel:=/cmd_vel_scaled）
  4. 本 launch（阶段 E：speed_limiter/patcher 都 false；阶段 F 依次打开）
  5. RViz 2D Pose Estimate 给初值——不给 AMCL 不发 map->odom，全链等死（守则五）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ══ 阶段 F 前必改：实车场地的任务航点/门洞/出发位 ═════════════════
# 现在是仿真 lab 世界的占位值——实车按实测场地（建图后在 RViz 里点出来）
# 覆盖；不改的话 classifier 的 block_path/off_path 判定全是错的。
REAL_TASK_GOALS = [(3.5, 3.2), (8.0, 4.4), (9.8, 1.3), (2.6, 2.2)]
REAL_DOOR_GAPS = [(5.7, 3.4, 1.0)]     # (x, y, 半宽)
REAL_SPAWN = (2.3, 2.4)                # 巡逻出发位（路径段起点）
# ═════════════════════════════════════════════════════════════════


def generate_launch_description():
    pkg = get_package_share_directory('ranger_mini_v3_nav2')
    bringup = get_package_share_directory('nav2_bringup')

    params_file = os.path.join(pkg, 'config', 'nav2_params_real.yaml')
    # 故意指向不存在的文件：实车地图（阶段 D 建成）没放进 maps/ 前启动即报错，
    # 好过静默加载仿真 lab 地图（fail fast，守则精神）
    default_map = os.path.join(pkg, 'maps', 'REAL_ROBOT_MAP.yaml')
    rviz_config = os.path.join(bringup, 'rviz', 'nav2_default_view.rviz')

    map_yaml = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')
    base_frame = LaunchConfiguration('base_frame')
    lidar_frame = LaunchConfiguration('lidar_frame')

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'localization_launch.py')),
        launch_arguments={
            'map': map_yaml,
            'use_sim_time': 'false',
            'autostart': autostart,
            'params_file': params_file,
        }.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'autostart': autostart,
            'params_file': params_file,
        }.items(),
    )

    # 雷达安装位静态 TF base_link -> lidar_frame；xyz/yaw 按实测填。
    # 出厂栈若已发这条 TF（view_frames 实查），lidar_static_tf:=false 关掉，
    # 否则 TF_REPEATED_DATA 抖动。
    lidar_static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        output='screen',
        condition=IfCondition(LaunchConfiguration('lidar_static_tf')),
        arguments=[
            '--x', LaunchConfiguration('tf_x'),
            '--y', LaunchConfiguration('tf_y'),
            '--z', LaunchConfiguration('tf_z'),
            '--yaw', LaunchConfiguration('tf_yaw'),
            '--frame-id', base_frame,
            '--child-frame-id', lidar_frame,
        ],
    )

    # 16 线点云 -> 2D 激光：把 cloud_in 高度切片投影成 /scan（阶段 C 核心）。
    # min/max_height 是 target_frame(=base_frame) 坐标系下的切片带——
    # 按雷达安装高度实测调：太低吃地面回波，太高漏低矮障碍（料堆半高 0.3m）。
    cloud_to_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        output='screen',
        remappings=[
            ('cloud_in', LaunchConfiguration('cloud_topic')),
            ('scan', LaunchConfiguration('scan_topic')),
        ],
        parameters=[{
            'target_frame': base_frame,
            'transform_tolerance': 0.1,
            'min_height': LaunchConfiguration('min_height'),
            'max_height': LaunchConfiguration('max_height'),
            'angle_min': -3.1415926,
            'angle_max': 3.1415926,
            'angle_increment': 0.00873,   # 0.5°/束，360° ≈ 720 束
            'scan_time': 0.1,
            'range_min': 0.1,
            'range_max': 18.0,
            'use_inf': True,
            'use_sim_time': False,
        }],
    )

    # 阶段 F1：/cmd_vel -> 限幅 -> /cmd_vel_scaled（底盘驱动同步 remap，见文件头）
    limiter = Node(
        package='ranger_mini_v3_navigation',
        executable='cmd_vel_speed_limiter',
        name='cmd_vel_speed_limiter',
        output='screen',
        condition=IfCondition(LaunchConfiguration('speed_limiter')),
        parameters=[{'use_sim_time': False}],
    )

    # 阶段 F2：事件 -> 分类 -> costmap 补丁（事件源先人工 pub 验证，F3 再上检测器）
    patcher = Node(
        package='ranger_mini_v3_navigation',
        executable='change_costmap_patcher',
        name='change_costmap_patcher',
        output='screen',
        condition=IfCondition(LaunchConfiguration('patcher')),
        parameters=[{
            'use_sim_time': False,
            # ROS 2 参数不支持嵌套数组：一维扁平（2026-11-13 修复）
            'task_goals': [float(v) for g in REAL_TASK_GOALS for v in g],
            'door_gaps': [float(v) for g in REAL_DOOR_GAPS for v in g],
            'spawn_point': list(REAL_SPAWN),
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz')),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': False}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map', default_value=default_map,
            description='实车地图 YAML（阶段 D Cartographer 建图后放入 maps/）'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否启动 RViz（含 2D Pose Estimate 给初值工具）'),
        DeclareLaunchArgument(
            'base_frame', default_value='base_link',
            description='底盘基坐标 frame（上车 view_frames 实查后对齐）'),
        DeclareLaunchArgument(
            'lidar_frame', default_value='rslidar',
            description='雷达点云 frame（上车 view_frames 实查后对齐）'),
        DeclareLaunchArgument(
            'lidar_static_tf', default_value='true',
            description='true=本 launch 发 base_link->lidar 静态 TF（出厂已发则关）'),
        DeclareLaunchArgument(
            'tf_x', default_value='0.41',
            description='雷达安装位 x（m；0.41=上游 URDF 值，注释明言与真机出厂'
                        'open_rslidar 静态 TF 一致——上车 view_frames 核对即可）'),
        DeclareLaunchArgument('tf_y', default_value='0.0',
                              description='雷达安装位 y（m，实测填）'),
        DeclareLaunchArgument('tf_z', default_value='0.0',
                              description='雷达安装位 z（m，实测填）'),
        DeclareLaunchArgument('tf_yaw', default_value='0.0',
                              description='雷达安装偏航（rad，实测填）'),
        DeclareLaunchArgument(
            'cloud_topic', default_value='/rslidar_points',
            description='雷达点云话题（出厂 rslidar_sdk 通常发这个，实查确认）'),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument(
            'min_height', default_value='0.02',
            description='切片带下沿（m，base_link 系，按安装高度实测调）'),
        DeclareLaunchArgument(
            'max_height', default_value='0.30',
            description='切片带上沿（m；覆盖料堆半高，避地面回波）'),
        DeclareLaunchArgument(
            'speed_limiter', default_value='false',
            description='阶段 F1 打开；打开时底盘驱动必须 remap 收 /cmd_vel_scaled'),
        DeclareLaunchArgument(
            'patcher', default_value='false',
            description='阶段 F2 打开（事件分类+补丁；先人工发事件验证）'),
        localization,
        navigation,
        lidar_static_tf,
        cloud_to_scan,
        limiter,
        patcher,
        rviz,
    ])
