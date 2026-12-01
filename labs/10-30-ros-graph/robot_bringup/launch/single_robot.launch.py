from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    namespace = LaunchConfiguration('namespace')
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot_1'),
        Node(package='robot_core', executable='driver', namespace=namespace, output='screen'),
        Node(package='robot_core', executable='sensor', namespace=namespace, output='screen'),
        Node(package='robot_monitor', executable='monitor', namespace=namespace, output='screen'),
    ])
