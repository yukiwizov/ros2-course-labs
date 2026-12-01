from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    nodes = []
    for namespace, reading in [('robot_1', 'robot_1 sensor online'),
                               ('robot_2', 'robot_2 sensor online')]:
        nodes.extend([
            Node(package='robot_core', executable='driver', namespace=namespace,
                 output='screen'),
            Node(package='robot_core', executable='sensor', namespace=namespace,
                 parameters=[{'reading': reading}], output='screen'),
            Node(package='robot_monitor', executable='monitor', namespace=namespace,
                 output='screen'),
        ])
    return LaunchDescription(nodes)
