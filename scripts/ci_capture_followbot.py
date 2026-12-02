#!/usr/bin/env python3
"""Capture real Gazebo camera and Follow-bot debug output for CI evidence."""
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class EvidenceCapture(Node):
    def __init__(self, output_dir):
        super().__init__('followbot_evidence_capture')
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.bridge = CvBridge()
        self.raw = None
        self.annotated = None
        self.mask = None
        self.frames = 0
        self.commands = []
        self.odom_samples = []
        self.create_subscription(Image, '/camera/image_raw', self.raw_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/followbot/debug/original', self.annotated_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/followbot/debug/mask', self.mask_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)

    def raw_cb(self, msg):
        try:
            self.raw = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.frames += 1
        except Exception as exc:
            self.get_logger().error(f'raw image decode failed: {exc}')

    def annotated_cb(self, msg):
        try:
            self.annotated = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:
            self.get_logger().error(f'annotated image decode failed: {exc}')

    def mask_cb(self, msg):
        try:
            self.mask = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        except Exception as exc:
            self.get_logger().error(f'mask image decode failed: {exc}')

    def cmd_cb(self, msg):
        self.commands.append((float(msg.linear.x), float(msg.angular.z)))

    def odom_cb(self, msg):
        position = msg.pose.pose.position
        self.odom_samples.append((time.monotonic(), float(position.x), float(position.y)))

    def save(self):
        if self.raw is None or self.annotated is None or self.mask is None:
            raise RuntimeError('camera, annotated debug image and mask were not all received')
        if self.frames < 5:
            raise RuntimeError(f'camera frame rate too low: only {self.frames} frames captured')
        mask_pixels = int(np.count_nonzero(self.mask))
        # Persist raw/debug frames before assertions so failed detections remain
        # inspectable from the uploaded CI artifact.
        cv2.imwrite(str(self.output_dir / '01-camera-raw.png'), self.raw)
        cv2.imwrite(str(self.output_dir / '02-followbot-annotated.png'), self.annotated)
        cv2.imwrite(str(self.output_dir / '03-yellow-mask.png'), self.mask)
        if mask_pixels == 0:
            (self.output_dir / 'followbot_metrics.txt').write_text(
                f'camera_frames={self.frames}\nmask_pixels=0\ncmd_vel_messages={len(self.commands)}\n',
                encoding='utf-8')
            raise RuntimeError('yellow track was not detected in the Gazebo camera mask')
        mask_fraction = mask_pixels / float(self.mask.shape[0] * self.mask.shape[1])
        if mask_fraction < 0.001:
            raise RuntimeError(
                f'yellow mask is too small to be a stable track ({mask_fraction:.3%})')
        if mask_fraction > 0.85:
            (self.output_dir / 'followbot_metrics.txt').write_text(
                f'camera_frames={self.frames}\nmask_pixels={mask_pixels}\n'
                f'mask_fraction={mask_fraction:.3f}\ncmd_vel_messages={len(self.commands)}\n',
                encoding='utf-8')
            raise RuntimeError(f'yellow mask covers too much of the image ROI ({mask_fraction:.1%}); expected a visible track, not a full yellow field')
        moving = [command for command in self.commands if abs(command[0]) > 1e-4]
        if not moving:
            raise RuntimeError('Follow-bot never published a forward tracking command')
        angular = [command for command in self.commands if abs(command[1]) > 1e-3]
        if not angular:
            raise RuntimeError(
                'Follow-bot detected a line but never steered; the course image may be centered or static')
        if len(self.odom_samples) < 10:
            raise RuntimeError(
                f'not enough odometry samples to verify motion: {len(self.odom_samples)}')
        path_length = sum(
            float(np.hypot(x2 - x1, y2 - y1))
            for (_, x1, y1), (_, x2, y2)
            in zip(self.odom_samples, self.odom_samples[1:]))
        if path_length < 0.20:
            raise RuntimeError(
                f'robot did not travel far enough while following the course: {path_length:.3f} m')
        full_mask = np.zeros(self.raw.shape[:2], dtype=np.uint8)
        mask_resized = cv2.resize(self.mask, (self.raw.shape[1], self.mask.shape[0]))
        full_mask[-mask_resized.shape[0]:, :] = mask_resized
        color_mask = cv2.cvtColor(full_mask, cv2.COLOR_GRAY2BGR)
        overlay = cv2.addWeighted(self.raw, 0.65, color_mask, 0.35, 0.0)
        cv2.imwrite(str(self.output_dir / '04-camera-mask-overlay.png'), overlay)
        angular = [command[1] for command in self.commands if abs(command[1]) > 1e-3]
        (self.output_dir / 'followbot_metrics.txt').write_text(
            f'camera_frames={self.frames}\nmask_pixels={mask_pixels}\n'
            f'mask_fraction={mask_fraction:.4f}\n'
            f'cmd_vel_messages={len(self.commands)}\n'
            f'forward_commands={len(moving)}\nangular_commands={len(angular)}\n'
            f'odom_samples={len(self.odom_samples)}\npath_length_m={path_length:.3f}\n',
            encoding='utf-8')
        with (self.output_dir / 'followbot_trajectory.csv').open('w', encoding='utf-8') as handle:
            handle.write('monotonic_time,x,y\n')
            for sample in self.odom_samples:
                handle.write(f'{sample[0]:.6f},{sample[1]:.6f},{sample[2]:.6f}\n')
        print(f'Follow-bot Gazebo evidence captured: frames={self.frames}, mask_pixels={mask_pixels}, path_length={path_length:.3f} m, commands={len(self.commands)}')


def main():
    if len(sys.argv) != 2:
        raise SystemExit('usage: ci_capture_followbot.py OUTPUT_DIR')
    rclpy.init()
    node = EvidenceCapture(sys.argv[1])
    deadline = time.monotonic() + 45.0
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.save()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
