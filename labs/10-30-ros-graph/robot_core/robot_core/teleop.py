import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


HELP = "Keyboard: w/s forward/back, a/d rotate, space stop, q quit"


class Teleop(Node):
    """Terminal keyboard teleop publishing Twist to the relative cmd_vel topic."""

    def __init__(self):
        super().__init__('teleop')
        self.declare_parameter('linear_speed', 0.25)
        self.declare_parameter('angular_speed', 0.8)
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.linear_speed = float(self.get_parameter('linear_speed').value)
        self.angular_speed = float(self.get_parameter('angular_speed').value)
        topic = str(self.get_parameter('cmd_vel_topic').value)
        self.publisher = self.create_publisher(Twist, topic, 10)
        self.get_logger().info(f'{HELP}; publishing to {topic}')

    def publish_key(self, key):
        msg = Twist()
        if key == 'w':
            msg.linear.x = self.linear_speed
        elif key == 's':
            msg.linear.x = -self.linear_speed
        elif key == 'a':
            msg.angular.z = self.angular_speed
        elif key == 'd':
            msg.angular.z = -self.angular_speed
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Teleop()
    if not sys.stdin.isatty():
        node.get_logger().error('teleop requires an interactive terminal')
        node.destroy_node()
        rclpy.shutdown()
        return

    stdin_fd = sys.stdin.fileno()
    settings = termios.tcgetattr(stdin_fd)
    print(HELP, flush=True)
    try:
        tty.setraw(stdin_fd)
        while rclpy.ok():
            ready, _, _ = select.select([stdin_fd], [], [], 0.1)
            if not ready:
                rclpy.spin_once(node, timeout_sec=0.0)
                continue
            key = os.read(stdin_fd, 1).decode('utf-8', errors='ignore').lower()
            if not key:
                continue
            if key == 'q':
                break
            node.publish_key(key)
            rclpy.spin_once(node, timeout_sec=0.0)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.publisher.publish(Twist())
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
