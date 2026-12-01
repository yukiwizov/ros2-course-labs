from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='visual_follow',
            executable='follow_line',
            name='follow_line',
            output='screen',
            parameters=[{
                'image_topic': '/camera/image_raw',
                'cmd_vel_topic': '/cmd_vel',
                'roi_top_fraction': 0.45,
                'linear_speed': 0.12,
                'angular_gain': 1.4,
                'image_timeout': 0.6,
            }],
        ),
    ])
