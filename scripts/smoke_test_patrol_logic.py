#!/usr/bin/env python3
"""Headless checks for the 2-D constant-speed patrol model."""

import math

import rclpy
from nav_msgs.msg import Odometry

from patrol_robot.patrol_node import (
    PatrolNode, planar_distance, planar_velocity_to_target,
)


def main():
    command = planar_velocity_to_target(3.0, 4.0, 0.2, 0.01)
    assert math.isclose(command.linear.x, 0.12, abs_tol=1e-9)
    assert math.isclose(command.linear.y, 0.16, abs_tol=1e-9)
    assert math.isclose(
        math.hypot(command.linear.x, command.linear.y), 0.2, abs_tol=1e-9)
    assert command.angular.x == command.angular.y == command.angular.z == 0.0

    stopped = planar_velocity_to_target(0.0, 0.0, 0.2, 0.01)
    assert stopped.linear.x == stopped.linear.y == stopped.angular.z == 0.0
    assert math.isclose(planar_distance(0.0, 0.0, 3.0, 4.0), 5.0)

    rclpy.init()
    node = PatrolNode()
    try:
        first = Odometry()
        first.pose.pose.position.x = 0.0
        first.pose.pose.position.y = 0.0
        second = Odometry()
        second.pose.pose.position.x = 3.0
        second.pose.pose.position.y = 4.0
        node.odom_callback(first)
        node.odom_callback(second)
        assert math.isclose(node._total_distance, 5.0, abs_tol=1e-6)
        print('Patrol logic smoke test passed: planar constant speed, no yaw, distance.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
