"""自动避障节点：读 /scan，用双状态状态机控制 /cmd_vel。

共两处 TODO。
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan


class Wander(Node):
    def __init__(self):
        super().__init__('wander')
        self.declare_parameter('safe_distance', 0.8)
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('angular_speed', 0.6)
        self.declare_parameter('spin_seconds', 3.0)
        self.declare_parameter('forward_seconds', 30.0)

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(LaserScan, 'scan', self.scan_cb, 10)

        self.range_ahead = float('inf')
        self.driving_forward = True
        self.state_change_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.timer_cb)
        self.get_logger().info('wander ready')

    def scan_cb(self, msg):
        # TODO(Part 2.1)：雷达数据处理

        pass

    def timer_cb(self):
        now = self.get_clock().now()
        safe = self.get_parameter('safe_distance').value
        linear = self.get_parameter('linear_speed').value
        angular = self.get_parameter('angular_speed').value
        spin = self.get_parameter('spin_seconds').value
        forward = self.get_parameter('forward_seconds').value

        elapsed = (now - self.state_change_time).nanoseconds / 1e9

        # TODO(Part 2.2)：状态机切换

        pass

        twist = Twist()
        if self.driving_forward:
            twist.linear.x = linear
        else:
            twist.angular.z = angular
        self.pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = Wander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
