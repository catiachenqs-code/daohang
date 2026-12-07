from setuptools import find_packages, setup

package_name = 'ranger_mini_v3_targetperception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/targetperception.yaml']),
        ('share/' + package_name + '/launch',
            ['launch/targetperception.launch.py']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='navigation team',
    maintainer_email='nav@todo.todo',
    description='L2 3D point-cloud target perception and odom-locked relative '
                'pose tracking for Ranger Mini V3.',
    license='BSD',
    entry_points={
        'console_scripts': [
            'targetperception_node = ranger_mini_v3_targetperception.node:main',
        ],
    },
)
