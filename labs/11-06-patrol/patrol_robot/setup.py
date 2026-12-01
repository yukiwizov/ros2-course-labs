from setuptools import find_packages, setup

package_name = 'patrol_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 Course Labs',
    maintainer_email='maintainer@example.com',
    description='ROS 2 patrol action server and mode switch service.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_node = patrol_robot.patrol_node:main',
            'patrol_keyboard_teleop = patrol_robot.keyboard_teleop:main',
            'patrol_goal_client = patrol_robot.patrol_goal_client:main',
            'mode_switch_client = patrol_robot.mode_switch_client:main',
        ],
    },
)
