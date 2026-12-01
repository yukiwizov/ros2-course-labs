from setuptools import setup

package_name = 'robot_lab'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 Course Labs',
    maintainer_email='maintainer@example.com',
    description='Keyboard teleop, Wanderbot and mapping lab',
    license='MIT',
    entry_points={
        'console_scripts': [
            'key_publisher = robot_lab.key_publisher:main',
            'keys_to_twist = robot_lab.keys_to_twist:main',
            'wander = robot_lab.wander:main',
        ],
    },
)
