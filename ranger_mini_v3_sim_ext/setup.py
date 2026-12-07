from setuptools import find_packages, setup

package_name = 'ranger_mini_v3_sim_ext'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/collision_monitor_params.yaml',
             'config/nav2_3d_costmap_overlay.yaml']),
        ('share/' + package_name + '/launch',
            ['launch/collision_monitor.launch.py',
             'launch/depth_points.launch.py',
             'launch/nav2_safe.launch.py',
             'launch/sim_world.launch.py']),
        ('share/' + package_name + '/worlds',
            ['worlds/laboratory_recessed_supports.sdf',
             'worlds/laboratory_rebar_table.sdf']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='navigation team',
    maintainer_email='nav@todo.todo',
    description='Safety collision_monitor configs, depth_image_proc launch, '
                'omni 4WS kinematics, and recessed-supports test world.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'cmd_vel_to_joints_omni = ranger_mini_v3_sim_ext.cmd_vel_to_joints_omni:main',
            'depth_to_points = ranger_mini_v3_sim_ext.depth_to_points:main',
        ],
    },
)
