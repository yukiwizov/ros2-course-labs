#!/usr/bin/env python3
"""TurtleBot3 yellow-line follower with debug images and safe-stop watchdog."""

import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class FollowLine(Node):
    def __init__(self):
        super().__init__('follow_line')

        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('original_debug_topic', '/followbot/debug/original')
        self.declare_parameter('mask_debug_topic', '/followbot/debug/mask')
        self.declare_parameter('hsv_lower', [18, 90, 90])
        self.declare_parameter('hsv_upper', [38, 255, 255])
        self.declare_parameter('roi_top_fraction', 0.45)
        self.declare_parameter('min_line_area', 250.0)
        self.declare_parameter('linear_speed', 0.12)
        self.declare_parameter('angular_gain', 1.4)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('image_timeout', 0.6)
        self.declare_parameter('morphology_kernel', 5)

        p = self.get_parameter
        self.hsv_lower = np.array(p('hsv_lower').value, dtype=np.uint8)
        self.hsv_upper = np.array(p('hsv_upper').value, dtype=np.uint8)
        self.roi_top_fraction = self.clamp(
            float(p('roi_top_fraction').value), 0.0, 0.99)
        self.min_line_area = float(p('min_line_area').value)
        self.linear_speed = float(p('linear_speed').value)
        self.angular_gain = float(p('angular_gain').value)
        self.max_angular_speed = float(p('max_angular_speed').value)
        self.image_timeout = float(p('image_timeout').value)
        self.kernel_size = max(1, int(p('morphology_kernel').value))
        if self.kernel_size % 2 == 0:
            self.kernel_size += 1

        self.bridge = CvBridge()
        self.last_image_time = None

        self.cmd_pub = self.create_publisher(
            Twist, str(p('cmd_vel_topic').value), 10)
        self.original_pub = self.create_publisher(
            Image, str(p('original_debug_topic').value), 10)
        self.mask_pub = self.create_publisher(
            Image, str(p('mask_debug_topic').value), 10)
        self.image_sub = self.create_subscription(
            Image, str(p('image_topic').value), self.image_callback,
            qos_profile_sensor_data)
        self.watchdog = self.create_timer(0.1, self.watchdog_callback)

        self.get_logger().info(
            f'Following yellow line from {p("image_topic").value}; '
            f'publishing velocity to {p("cmd_vel_topic").value}.')

    @staticmethod
    def clamp(value, low, high):
        return max(low, min(high, value))

    def publish_stop(self):
        if not rclpy.ok():
            return
        try:
            self.cmd_pub.publish(Twist())
        except Exception as exc:
            self.get_logger().debug(f'Skipping stop publish during shutdown: {exc}')

    def image_callback(self, msg):
        self.last_image_time = time.monotonic()
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().error(f'Could not decode camera image: {exc}')
            self.publish_stop()
            return

        height, width = frame.shape[:2]
        roi_y = int(height * self.roi_top_fraction)
        roi = frame[roi_y:, :]

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.hsv_lower, self.hsv_upper)
        kernel = np.ones((self.kernel_size, self.kernel_size), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        moments = cv2.moments(mask)
        annotated = frame.copy()
        image_center_x = width // 2
        cv2.line(annotated, (image_center_x, roi_y),
                 (image_center_x, height - 1), (255, 0, 0), 2)

        command = Twist()
        line_found = moments['m00'] >= self.min_line_area

        if line_found:
            center_x = int(moments['m10'] / moments['m00'])
            center_y = int(moments['m01'] / moments['m00']) + roi_y
            error = (center_x - image_center_x) / max(1.0, width / 2.0)

            cv2.circle(annotated, (center_x, center_y), 7, (0, 0, 255), -1)
            cv2.putText(
                annotated, f'error={error:+.3f}',
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                (0, 255, 0), 2)

            # Image-right means the robot must steer right (negative ROS yaw).
            command.angular.z = self.clamp(
                -self.angular_gain * error,
                -self.max_angular_speed, self.max_angular_speed)
            speed_scale = max(0.25, 1.0 - 0.65 * abs(error))
            command.linear.x = self.linear_speed * speed_scale
        else:
            cv2.putText(
                annotated, 'LINE LOST - STOP',
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.65,
                (0, 0, 255), 2)

        self.cmd_pub.publish(command)

        original_debug = self.bridge.cv2_to_imgmsg(
            annotated, encoding='bgr8')
        original_debug.header = msg.header
        mask_debug = self.bridge.cv2_to_imgmsg(mask, encoding='mono8')
        mask_debug.header = msg.header
        self.original_pub.publish(original_debug)
        self.mask_pub.publish(mask_debug)

    def watchdog_callback(self):
        if self.last_image_time is None:
            self.publish_stop()
            return
        if time.monotonic() - self.last_image_time > self.image_timeout:
            self.publish_stop()

    def destroy_node(self):
        # Publish several stop messages so a final zero command is not lost
        # during a normal node shutdown.
        for _ in range(3):
            self.publish_stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FollowLine()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
