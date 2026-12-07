from setuptools import find_packages, setup

package_name = 'ranger_mini_v3_docking'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/docking.yaml', 'config/docking_l2.yaml',
             'config/apriltag_pose.yaml']),
        ('share/' + package_name + '/launch',
            ['launch/docking.launch.py']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='navigation team',
    maintainer_email='nav@todo.todo',
    description='S3 precise docking for Ranger Mini V3: pose fusion, '
                'docking controller, sequencer, and DockToStation action server.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'docking_node = ranger_mini_v3_docking.node:main',
            'apriltag_pose_node = ranger_mini_v3_docking.apriltag_pose_node:main',
        ],
    },
)
