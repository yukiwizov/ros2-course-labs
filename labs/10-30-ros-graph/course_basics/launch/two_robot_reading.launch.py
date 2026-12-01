from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    nodes = []
    for namespace, value in [('robot1', 1.0), ('robot2', 2.0)]:
        nodes.extend([
            Node(
                package='course_basics',
                executable='reading_publisher',
                namespace=namespace,
                name='reading_publisher',
                parameters=[{'value': value, 'topic': 'reading'}],
                output='screen',
            ),
            Node(
                package='course_basics',
                executable='reading_subscriber',
                namespace=namespace,
                name='reading_subscriber',
                parameters=[{'topic': 'reading'}],
                output='screen',
            ),
        ])
    return LaunchDescription(nodes)
