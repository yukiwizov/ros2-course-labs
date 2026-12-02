#!/usr/bin/env python3
"""Capture real Gazebo Wanderbot LaserScan and cmd_vel behavior."""
import csv
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class WanderCapture(Node):
    def __init__(self, output_dir):
        super().__init__('wander_evidence_capture')
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.started = time.monotonic()
        self.scans = 0
        self.commands = []
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)

    def scan_cb(self, _msg):
        self.scans += 1

    def cmd_cb(self, msg):
        self.commands.append((time.monotonic() - self.started, float(msg.linear.x), float(msg.angular.z)))

    def save(self):
        linear = [row for row in self.commands if abs(row[1]) > 1e-4]
        angular = [row for row in self.commands if abs(row[2]) > 1e-4]
        zero = [row for row in self.commands if abs(row[1]) <= 1e-4 and abs(row[2]) <= 1e-4]
        with (self.output_dir / 'wander_cmd_vel.csv').open('w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(['elapsed_sec', 'linear_x_mps', 'angular_z_rps'])
            writer.writerows(self.commands)
        metrics = (
            f'scan_messages={self.scans}\n'
            f'cmd_vel_messages={len(self.commands)}\n'
            f'forward_commands={len(linear)}\n'
            f'rotate_commands={len(angular)}\n'
            f'stop_commands={len(zero)}\n'
        )
        (self.output_dir / 'wander_metrics.txt').write_text(metrics, encoding='utf-8')
        print(metrics, end='')
        if self.scans < 10 or len(self.commands) < 10 or not linear or not angular:
            raise RuntimeError('Wanderbot did not demonstrate fresh scans plus forward and rotate commands')


def main():
    if len(sys.argv) != 3:
        raise SystemExit('usage: ci_capture_wander.py OUTPUT_DIR DURATION_SECONDS')
    output_dir = sys.argv[1]
    duration = float(sys.argv[2])
    rclpy.init()
    node = WanderCapture(output_dir)
    deadline = time.monotonic() + duration
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.save()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
