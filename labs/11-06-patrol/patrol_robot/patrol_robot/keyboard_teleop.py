#!/usr/bin/env python3
"""Terminal keyboard teleop publishing to the patrol node's teleop input."""

import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class KeyboardTeleop(Node):
    """Publish held-key velocity commands and stop when key repeat expires."""

    def __init__(self):
        super().__init__('patrol_keyboard_teleop')
        self.declare_parameter('teleop_topic', '/teleop/cmd_vel')
        self.declare_parameter('linear_speed', 0.20)
        self.declare_parameter('angular_speed', 0.90)
        self.declare_parameter('key_timeout', 0.65)
        self.publisher = self.create_publisher(
            Twist, str(self.get_parameter('teleop_topic').value), 10)
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        self.key_timeout = float(self.get_parameter('key_timeout').value)
        self.get_logger().info(
            'W/S forward/back, A/D rotate, space stop, Q quit; '
            f'publishing to {self.get_parameter("teleop_topic").value}')

    def publish_stop(self):
        self.publisher.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardTeleop()
    if not sys.stdin.isatty():
        node.get_logger().error('keyboard_teleop requires an interactive terminal')
        node.destroy_node()
        rclpy.shutdown()
        return

    stdin_fd = sys.stdin.fileno()
    settings = termios.tcgetattr(stdin_fd)
    current = Twist()
    last_key_time = 0.0
    print('W/S forward/back, A/D rotate, space stop, Q quit', flush=True)
    try:
        tty.setraw(stdin_fd)
        while rclpy.ok():
            ready, _, _ = select.select([stdin_fd], [], [], 0.05)
            if ready:
                key = os.read(stdin_fd, 1).decode('utf-8', errors='ignore').lower()
                if not key:
                    continue
                if key == 'q':
                    break
                current = Twist()
                if key == 'w':
                    current.linear.x = node.linear_speed
                elif key == 's':
                    current.linear.x = -node.linear_speed
                elif key == 'a':
                    current.angular.z = node.angular_speed
                elif key == 'd':
                    current.angular.z = -node.angular_speed
                last_key_time = time.monotonic()

            if (last_key_time == 0.0
                    or time.monotonic() - last_key_time > node.key_timeout):
                current = Twist()
            node.publisher.publish(current)
            rclpy.spin_once(node, timeout_sec=0.0)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.publish_stop()
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
