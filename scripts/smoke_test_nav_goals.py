#!/usr/bin/env python3
"""Check the Nav2 waypoint client's import, parameter parsing and goal geometry."""

import math

import rclpy
from nav2_simple_commander.robot_navigator import TaskResult

from robot_nav.nav_goals import NavGoals


def main():
    rclpy.init()
    navigator = NavGoals()
    try:
        if navigator.frame_id != "map":
            raise AssertionError("Default waypoint frame should be map")
        if len(navigator.waypoints) != 2:
            raise AssertionError("Default configuration should contain two waypoint triples")

        yaw = math.pi / 2.0
        goal = navigator.build_goal(1.25, -0.5, yaw)
        if goal.header.frame_id != "map":
            raise AssertionError("Goal frame_id should be map")
        if abs(goal.pose.position.x - 1.25) > 1e-9:
            raise AssertionError("Goal x coordinate was not preserved")
        if abs(goal.pose.position.y + 0.5) > 1e-9:
            raise AssertionError("Goal y coordinate was not preserved")
        expected = math.sqrt(0.5)
        if abs(goal.pose.orientation.z - expected) > 1e-9:
            raise AssertionError("Yaw-to-quaternion z component is incorrect")
        if abs(goal.pose.orientation.w - expected) > 1e-9:
            raise AssertionError("Yaw-to-quaternion w component is incorrect")

        if navigator.next_waypoint_index(0, 2) != 1:
            raise AssertionError("Patrol should advance to the next waypoint")
        if navigator.next_waypoint_index(1, 2) != 0:
            raise AssertionError("Patrol should wrap from the last waypoint to the first")

        navigator.feedback_cb(None)
        navigator.result_cb(TaskResult.SUCCEEDED)
        print("Nav2 waypoint-client smoke test passed: import, parameters, pose, quaternion and cyclic waypoint progression.")
    finally:
        navigator.destroyNode()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
