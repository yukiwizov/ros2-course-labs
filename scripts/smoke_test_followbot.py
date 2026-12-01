#!/usr/bin/env python3
"""Exercise the visual follower with synthetic yellow-line and line-loss frames."""

import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from visual_follow.follow_line import FollowLine


class Probe(Node):
    def __init__(self):
        super().__init__("followbot_smoke_probe")
        self.image_pub = self.create_publisher(
            Image, "/camera/image_raw", qos_profile_sensor_data)
        self.last_command = None
        self.last_command_time = 0.0
        self.debug_original = None
        self.debug_mask = None
        self.command_sub = self.create_subscription(
            Twist, "/cmd_vel", self.on_command, 10)
        self.original_sub = self.create_subscription(
            Image, "/followbot/debug/original",
            lambda msg: setattr(self, "debug_original", msg), 10)
        self.mask_sub = self.create_subscription(
            Image, "/followbot/debug/mask",
            lambda msg: setattr(self, "debug_mask", msg), 10)

    def on_command(self, msg):
        self.last_command = msg
        self.last_command_time = time.monotonic()


def wait_for(predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


def main():
    rclpy.init()
    follower = FollowLine()
    probe = Probe()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(follower)
    executor.add_node(probe)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    bridge = CvBridge()

    try:
        if not wait_for(lambda: probe.image_pub.get_subscription_count() > 0):
            raise RuntimeError("Follower did not subscribe to camera images")

        yellow_frame = np.zeros((240, 320, 3), dtype=np.uint8)
        cv2.rectangle(yellow_frame, (210, 150), (250, 220), (0, 255, 255), -1)
        yellow_msg = bridge.cv2_to_imgmsg(yellow_frame, encoding="bgr8")
        yellow_msg.header.frame_id = "camera_optical_frame"

        for _ in range(8):
            probe.image_pub.publish(yellow_msg)
            time.sleep(0.1)

        if not wait_for(lambda: probe.last_command is not None):
            raise RuntimeError("Follower did not publish a velocity command")
        if probe.last_command.linear.x <= 0.0 or probe.last_command.angular.z >= 0.0:
            raise AssertionError(
                "A yellow line right of image center should command forward/right steering")
        if not wait_for(lambda: (
                probe.debug_original is not None and probe.debug_mask is not None)):
            raise RuntimeError("Follower did not publish both debug image topics")

        left_frame = np.zeros((240, 320, 3), dtype=np.uint8)
        cv2.rectangle(left_frame, (70, 150), (110, 220), (0, 255, 255), -1)
        left_msg = bridge.cv2_to_imgmsg(left_frame, encoding="bgr8")
        left_msg.header.frame_id = "camera_optical_frame"
        previous_time = probe.last_command_time
        for _ in range(8):
            probe.image_pub.publish(left_msg)
            time.sleep(0.1)
        if not wait_for(lambda: (
                probe.last_command_time > previous_time
                and probe.last_command.angular.z > 0.0)):
            raise AssertionError(
                "A yellow line left of image center should command left steering")

        # Stop publishing images: the watchdog must stop the previously moving robot.
        time.sleep(0.8)
        if (abs(probe.last_command.linear.x) > 1e-6
                or abs(probe.last_command.angular.z) > 1e-6):
            raise AssertionError("Camera image timeout must publish a zero Twist")

        black_frame = np.zeros((240, 320, 3), dtype=np.uint8)
        black_msg = bridge.cv2_to_imgmsg(black_frame, encoding="bgr8")
        black_msg.header.frame_id = "camera_optical_frame"
        previous_time = probe.last_command_time
        for _ in range(8):
            probe.image_pub.publish(black_msg)
            time.sleep(0.1)

        if not wait_for(lambda: probe.last_command_time > previous_time):
            raise RuntimeError("Follower did not process the line-loss frame")
        if (abs(probe.last_command.linear.x) > 1e-6
                or abs(probe.last_command.angular.z) > 1e-6):
            raise AssertionError("Follower must stop when the yellow line is lost")

        print("Follow-bot smoke test passed: visual steering sign and line-loss stop.")
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        follower.destroy_node()
        probe.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
