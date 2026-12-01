from setuptools import find_packages, setup

package_name = 'robot_core'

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
    description='ROS 2 robot driver, sensor and keyboard teleop nodes.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'driver = robot_core.driver:main',
        'sensor = robot_core.sensor:main',
        'teleop = robot_core.teleop:main',
        'teleop_fanout = robot_core.teleop_fanout:main',
    ]},
)
