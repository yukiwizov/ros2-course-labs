from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='inspection_robot',
            executable='inspection_station_task',
            name='inspection_station_task',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='inspection_robot',
            executable='inspection_docking',
            name='inspection_visual_docking',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='inspection_robot',
            executable='inspection_scheduler',
            name='inspection_scheduler',
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
