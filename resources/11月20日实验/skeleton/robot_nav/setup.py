from setuptools import setup

package_name = 'robot_nav'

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
    maintainer='TA',
    maintainer_email='ta@example.com',
    description='Lab4: send navigation waypoints with Nav2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'nav_goals = robot_nav.nav_goals:main',
        ],
    },
)
