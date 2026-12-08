from setuptools import find_packages, setup

package_name = 'inspection_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/inspection.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ROS 2 Course Labs',
    maintainer_email='maintainer@example.com',
    description='Autonomous inspection robot scheduler, vision docking, station task node and CLI.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'inspection_scheduler = inspection_robot.scheduler:main',
            'inspection_station_task = inspection_robot.station_task:main',
            'inspection_docking = inspection_robot.docking:main',
            'inspection_cli = inspection_robot.cli:main',
        ],
    },
)
