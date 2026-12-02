"""Simple two-state Wanderbot controller using the front LaserScan sector."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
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
        self.declare_parameter('front_angle_degrees', 15.0)
        self.declare_parameter('scan_timeout', 0.5)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(
            LaserScan, 'scan', self.scan_cb, qos_profile_sensor_data)
        self.range_ahead = float('nan')
        self.last_scan_time = None
        self.driving_forward = True
        self.state_change_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.timer_cb)
        self.get_logger().info('wander ready')

    def scan_cb(self, msg):
        self.last_scan_time = time.monotonic()
        half_angle = math.radians(
            float(self.get_parameter('front_angle_degrees').value))
        valid = []
        for index, distance in enumerate(msg.ranges):
            angle = msg.angle_min + index * msg.angle_increment
            if abs(angle) > half_angle:
                continue
            if (math.isfinite(distance)
                    and msg.range_min < distance < msg.range_max):
                valid.append(distance)
        # Unknown front range is not equivalent to a clear path.
        self.range_ahead = min(valid) if valid else float('nan')

    def scan_is_fresh(self):
        timeout = float(self.get_parameter('scan_timeout').value)
        return (self.last_scan_time is not None
                and time.monotonic() - self.last_scan_time <= timeout)

    def timer_cb(self):
        if not self.scan_is_fresh() or not math.isfinite(self.range_ahead):
            self.pub.publish(Twist())
            return

        now = self.get_clock().now()
        safe = float(self.get_parameter('safe_distance').value)
        linear = float(self.get_parameter('linear_speed').value)
        angular = float(self.get_parameter('angular_speed').value)
        spin = float(self.get_parameter('spin_seconds').value)
        forward = float(self.get_parameter('forward_seconds').value)
        elapsed = (now - self.state_change_time).nanoseconds / 1e9

        if self.driving_forward:
            if self.range_ahead < safe or elapsed >= forward:
                self.driving_forward = False
                self.state_change_time = now
        elif elapsed >= spin:
            self.driving_forward = True
            self.state_change_time = now

        twist = Twist()
        if self.driving_forward:
            twist.linear.x = linear
        else:
            twist.angular.z = angular
        self.pub.publish(twist)

    def stop(self):
        self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = Wander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
