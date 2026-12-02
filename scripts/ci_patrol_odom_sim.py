#!/usr/bin/env python3
"""Deterministic 2-D point-robot odometry simulator for the Patrol action lab."""
import csv
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class PointRobotSim(Node):
    def __init__(self, output_dir):
        super().__init__('ci_point_robot_sim')
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.last_time = time.monotonic()
        self.rows = []
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
        self.create_timer(0.05, self.tick)

    def on_command(self, msg):
        self.vx = float(msg.linear.x)
        self.vy = float(msg.linear.y)

    def tick(self):
        now = time.monotonic()
        dt = max(0.0, min(now - self.last_time, 0.1))
        self.last_time = now
        self.x += self.vx * dt
        self.y += self.vy * dt
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.child_frame_id = 'base_link'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = self.vx
        msg.twist.twist.linear.y = self.vy
        self.publisher.publish(msg)
        self.rows.append((now, self.x, self.y, self.vx, self.vy))

    def save(self):
        path = self.output_dir / 'patrol_trajectory.csv'
        with path.open('w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(['monotonic_sec', 'x_m', 'y_m', 'vx_mps', 'vy_mps'])
            writer.writerows(self.rows)
        (self.output_dir / 'patrol_sim_metrics.txt').write_text(
            f'odom_messages={len(self.rows)}\n'
            f'final_x={self.x:.3f}\nfinal_y={self.y:.3f}\n', encoding='utf-8')


def main():
    output_dir = sys.argv[1] if len(sys.argv) > 1 else '/tmp/patrol_evidence'
    rclpy.init()
    node = PointRobotSim(output_dir)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.save()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
