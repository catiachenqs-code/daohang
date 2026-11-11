from setuptools import find_packages, setup

package_name = 'ranger_mini_v3_navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/scenario.launch.py']),
        ('share/' + package_name + '/scenarios',
            ['scenarios/baseline_static.yaml',
             'scenarios/pile_offpath.yaml',
             'scenarios/pile_light.yaml',
             'scenarios/pile_heavy.yaml',
             'scenarios/pile_doorblock.yaml',
             'scenarios/pile_extreme.yaml',
             'scenarios/pile_lifelong_scan.yaml',
             'scenarios/pile_lifelong_scan_del.yaml',
             'scenarios/pile_mid.yaml']),
        ('share/' + package_name + '/tasks',
            ['tasks/patrol_a.yaml',
             'tasks/m2_probe.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='navigation team',
    maintainer_email='nav@todo.todo',
    description='Change-injection scenarios + event logging + evaluation for Ranger Mini V3 navigation experiments.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'scenario_runner = ranger_mini_v3_navigation.scenario_runner:main',
            'change_event_logger = ranger_mini_v3_navigation.change_event_logger:main',
            'eval_runner = ranger_mini_v3_navigation.eval_runner:main',
            'change_costmap_patcher = ranger_mini_v3_navigation.change_costmap_patcher:main',
            'cmd_vel_speed_limiter = ranger_mini_v3_navigation.cmd_vel_speed_limiter:main',
            'perception_error_injector = ranger_mini_v3_navigation.perception_error_injector:main',
        ],
    },
)
