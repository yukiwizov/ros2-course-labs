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
        if NavGoals.parse_waypoints([0, 1, 0, 2, 3, 1.57]) != [
                (0.0, 1.0, 0.0), (2.0, 3.0, 1.57)]:
            raise AssertionError("Flattened waypoint triples were not parsed correctly")
        for invalid in ([], [1, 2], [0, float("nan"), 1]):
            try:
                NavGoals.parse_waypoints(invalid)
            except ValueError:
                pass
            else:
                raise AssertionError("Malformed or non-finite waypoints must be rejected")

        yaw = math.pi / 2.0
        goal = navigator.build_goal(1.25, -0.5, yaw)
        try:
            navigator.build_goal(float("inf"), 0.0, 0.0)
        except ValueError:
            pass
        else:
            raise AssertionError("Non-finite goal coordinates must be rejected")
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
        if NavGoals.cycle_limit_reached(5, 2, 3):
            raise AssertionError("Cycle limit must not trigger before all waypoint arrivals")
        if not NavGoals.cycle_limit_reached(6, 2, 3):
            raise AssertionError("Three complete two-waypoint cycles should trigger the limit")
        if NavGoals.cycle_limit_reached(100, 2, 0):
            raise AssertionError("A zero cycle limit should preserve unlimited patrol mode")

        navigator.feedback_cb(None)
        navigator.result_cb(TaskResult.SUCCEEDED)
        print("Nav2 waypoint-client smoke test passed: import, parameters, pose, quaternion and cyclic waypoint progression.")
    finally:
        navigator.destroyNode()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
