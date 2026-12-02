#!/usr/bin/env python3
"""Set AMCL initial pose and verify a real Nav2 navigate_to_pose goal."""
import time
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as NavPath
from PIL import Image, ImageDraw
import yaml
import csv
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_pose(navigator, x, y, yaw=0.0, stamp_now=True):
    import math
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    if stamp_now:
        pose.header.stamp = navigator.get_clock().now().to_msg()
    else:
        pose.header.stamp.sec = 0
        pose.header.stamp.nanosec = 0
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
    plan_points = []
    navigator.create_subscription(
        NavPath, '/plan',
        lambda msg: plan_points.__setitem__(slice(None), [
            (float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses
        ]), 10)
    try:
        navigator.setInitialPose(make_pose(navigator, -2.0, -0.5, 0.0, stamp_now=False))
        navigator.waitUntilNav2Active()
        time.sleep(3.0)
        goal = make_pose(navigator, -1.5, -0.5, 0.0)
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
        for _ in range(5):
            rclpy.spin_once(navigator, timeout_sec=0.1)
        result = navigator.getResult()
        elapsed = time.monotonic() - started
        with (out / 'nav2_plan.csv').open('w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(['x_map', 'y_map'])
            writer.writerows(plan_points)
        map_yaml = Path('/tmp/mapping_artifacts/map.yaml')
        map_data = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))
        map_image = Image.open(map_yaml.parent / map_data['image']).convert('RGB')
        scale = 8
        resampling = getattr(Image, "Resampling", Image)
        map_image = map_image.resize(
            (map_image.width * scale, map_image.height * scale),
            resampling.NEAREST)
        draw = ImageDraw.Draw(map_image)
        resolution = float(map_data['resolution'])
        origin_x, origin_y = map_data['origin'][:2]
        grid_grid_height = map_image.height // scale
        def pixel(point):
            return (scale * round((point[0] - origin_x) / resolution),
                    scale * (grid_height - 1 - round((point[1] - origin_y) / resolution)))
        if len(plan_points) > 1:
            draw.line([pixel(point) for point in plan_points], fill=(255, 40, 40), width=scale * 2)
        def marker_box(point, radius=3 * scale):
            px, py = pixel(point)
            return (px - radius, py - radius, px + radius, py + radius)
        draw.ellipse(marker_box((-2.0, -0.5)), fill=(40, 100, 255))
        draw.ellipse(marker_box((-1.5, -0.5)), fill=(40, 220, 80))
        draw.text((8, 8), 'Start (blue) / Goal (green) / Nav2 plan (red)', fill=(255, 0, 0))
        map_image.save(out / 'nav2_map_plan.png')
        result_name = {
            TaskResult.SUCCEEDED: 'SUCCEEDED',
            TaskResult.CANCELED: 'CANCELED',
            TaskResult.FAILED: 'FAILED',
        }.get(result, str(result))
        metrics = (
            'initial_pose_map=(-2.0,-0.5,0.0)\n'
            'goal_pose_map=(-1.5,-0.5,0.0)\n'
            f'result={result_name}\n'
            f'elapsed_seconds={elapsed:.2f}\n'
            f'feedback_messages={feedback_count}\n'
        )
        (out / 'nav2_metrics.txt').write_text(metrics, encoding='utf-8')
        print(metrics, end='', flush=True)
        if result != TaskResult.SUCCEEDED:
            raise RuntimeError(f'Nav2 goal failed: {result_name}')
        if len(plan_points) < 2:
            raise RuntimeError(f'Nav2 reported success but only {len(plan_points)} global plan poses were captured')
    finally:
        navigator.destroyNode()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
