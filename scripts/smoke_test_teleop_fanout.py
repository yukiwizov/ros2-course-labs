#!/usr/bin/env python3
"""Verify one Twist input reaches both robot namespace command topics."""

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from robot_core.teleop_fanout import TeleopFanout


class Probe(Node):
    def __init__(self):
        super().__init__('teleop_fanout_probe')
        self.received = {}
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(
            Twist, '/robot_1/cmd_vel',
            lambda msg: self.received.setdefault('robot_1', []).append(msg), 10)
        self.create_subscription(
            Twist, '/robot_2/cmd_vel',
            lambda msg: self.received.setdefault('robot_2', []).append(msg), 10)

    def publish_test_command(self):
        msg = Twist()
        msg.linear.x = 0.23
        msg.angular.z = -0.41
        self.publisher.publish(msg)


def main():
    rclpy.init()
    fanout = TeleopFanout()
    probe = Probe()
    executor = SingleThreadedExecutor()
    executor.add_node(fanout)
    executor.add_node(probe)
    try:
        deadline = time.monotonic() + 4.0
        next_publish = 0.0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_publish:
                probe.publish_test_command()
                next_publish = now + 0.1
            executor.spin_once(timeout_sec=0.05)
            if all(probe.received.get(name) for name in ('robot_1', 'robot_2')):
                break

        for robot in ('robot_1', 'robot_2'):
            messages = probe.received.get(robot, [])
            assert messages, f'No command received by {robot}'
            latest = messages[-1]
            assert abs(latest.linear.x - 0.23) < 1e-6
            assert abs(latest.angular.z + 0.41) < 1e-6
        print('Teleop fanout smoke test passed: one input reached both robots.')
    finally:
        executor.remove_node(probe)
        executor.remove_node(fanout)
        probe.destroy_node()
        fanout.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
