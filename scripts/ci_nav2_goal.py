#!/usr/bin/env python3
"""Set AMCL initial pose and verify a real Nav2 navigate_to_pose goal."""
import time
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, yaw=0.0):
    import math
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
    pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
    return pose


def main():
    out = Path('/tmp/nav2_evidence')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init(args=sys.argv)
    navigator = BasicNavigator(node_name='ci_nav2_goal')
    started = time.monotonic()
    feedback_count = 0
    try:
        navigator.setInitialPose(make_pose(navigator, 0.0, 0.0, 0.0))
        navigator.waitUntilNav2Active()
        time.sleep(3.0)
        goal = make_pose(navigator, 0.3, 0.2, 0.0)
        navigator.goToPose(goal)
        deadline = time.monotonic() + 180.0
        while rclpy.ok() and not navigator.isTaskComplete():
            feedback = navigator.getFeedback()
            if feedback is not None:
                feedback_count += 1
                remaining = getattr(feedback, 'distance_remaining', None)
                print(f'Nav2 feedback: distance_remaining={remaining}', flush=True)
            if time.monotonic() >= deadline:
                navigator.cancelTask()
                raise TimeoutError('Nav2 goal did not complete within 180 seconds')
            time.sleep(0.2)
        result = navigator.getResult()
        elapsed = time.monotonic() - started
        result_name = {
            TaskResult.SUCCEEDED: 'SUCCEEDED',
            TaskResult.CANCELED: 'CANCELED',
            TaskResult.FAILED: 'FAILED',
        }.get(result, str(result))
        metrics = (
            'initial_pose_map=(0.0,0.0,0.0)\n'
            'goal_pose_map=(0.3,0.2,0.0)\n'
            f'result={result_name}\n'
            f'elapsed_seconds={elapsed:.2f}\n'
            f'feedback_messages={feedback_count}\n'
        )
        (out / 'nav2_metrics.txt').write_text(metrics, encoding='utf-8')
        print(metrics, end='', flush=True)
        if result != TaskResult.SUCCEEDED:
            raise RuntimeError(f'Nav2 goal failed: {result_name}')
    finally:
        navigator.destroyNode()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
