#!/usr/bin/env python3
"""Drive a TurtleBot3 in a short square-like path for the Gazebo mapping CI run."""
import time
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class SquareDriver(Node):
    def __init__(self):
        super().__init__('ci_square_driver')
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)

    def command(self, linear, angular, duration):
        message = Twist()
        message.linear.x = float(linear)
        message.angular.z = float(angular)
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.publisher.publish(message)
            time.sleep(0.05)

    def run_path(self):
        deadline = time.monotonic() + 15.0
        while self.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.1)
        if self.publisher.get_subscription_count() == 0:
            raise RuntimeError('Gazebo has no /cmd_vel subscriber')
        for _ in range(4):
            self.command(0.14, 0.0, 5.0)
            self.command(0.0, 0.5, 3.14)
        self.command(0.0, 0.0, 1.0)


def main():
    rclpy.init()
    driver = SquareDriver()
    try:
        driver.run_path()
        print('Gazebo square-like drive sequence completed.')
    finally:
        driver.command(0.0, 0.0, 0.5)
        driver.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
