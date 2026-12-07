from setuptools import find_packages, setup

package_name = 'ranger_mini_v3_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            ['launch/three_stage_mock.launch.py',
             'launch/three_stage.launch.py']),
        ('share/' + package_name + '/config',
            ['config/destination_example.yaml',
             'config/synthetic_grid_example.yaml',
             'config/target_flat_task.yaml',
             'config/target_vertical_task.yaml',
             'config/target_rebar_table_task.yaml',
             'config/mock_stack_params.yaml',
             'config/real_stack_params.yaml']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='navigation team',
    maintainer_email='nav@todo.todo',
    description='S1 TaskMap + mission orchestration (navigation-docking pipeline).',
    license='BSD',
    entry_points={
        'console_scripts': [
            'mock_taskmap = ranger_mini_v3_mission.mock_taskmap:main',
            'mock_planner = ranger_mini_v3_mission.mock_planner:main',
            'mock_docker = ranger_mini_v3_mission.mock_docker:main',
            'mission_manager = ranger_mini_v3_mission.mission_manager:main',
            'fake_base = ranger_mini_v3_mission.fake_base:main',
            'fake_arm_node = ranger_mini_v3_mission.fake_arm_node:main',
        ],
    },
)
