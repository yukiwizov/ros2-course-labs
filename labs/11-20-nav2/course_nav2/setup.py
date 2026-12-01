from glob import glob
from setuptools import setup

package_name = 'course_nav2'

setup(
    name=package_name,
    version='0.1.0',
    packages=[],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 Course Labs',
    maintainer_email='maintainer@example.com',
    description='Launch wrapper for TurtleBot3 Waffle Nav2.',
    license='Apache-2.0',
)
