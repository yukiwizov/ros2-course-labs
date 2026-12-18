#!/usr/bin/env python3
"""Low-speed visual servoing for yellow station markers.

The controller uses the yellow marker centroid and apparent area from the RGB
camera, plus map-frame heading error from AMCL. It runs only after Nav2 completes
the pre-docking goal.
"""
import math
import threading
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
    QoSReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String

from inspection_interfaces.srv import DockStation


class VisualDockingNode(Node):
    def __init__(self):
        super().__init__('inspection_visual_docking')
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('dock_service', '/inspection/dock')
        self.declare_parameter('cancel_topic', '/inspection/docking/cancel')
        self.declare_parameter('target_area_fraction', 0.22)
        self.declare_parameter('area_tolerance', 0.015)
        self.declare_parameter('lateral_tolerance', 0.035)
        self.declare_parameter('angle_tolerance_deg', 4.0)
        self.declare_parameter('stable_frames', 8)
        self.declare_parameter('max_duration', 35.0)
        self.declare_parameter('camera_timeout', 1.0)
        self.declare_parameter('kp_lateral', 0.45)
        self.declare_parameter('kp_angle', 0.60)
        self.declare_parameter('kp_area', 0.32)
        self.declare_parameter('max_linear_speed', 0.055)
        self.declare_parameter('max_angular_speed', 0.30)
        self.declare_parameter('minimum_obstacle_distance', 0.20)
        self.declare_parameter('debug_image_dir', '/tmp/inspection_debug')

        self.bridge = CvBridge()
        self._lock = threading.RLock()
        self._latest_detection = None
        self._latest_frame = None
        self._latest_image_time = None
        self._latest_amcl_yaw = None
        self._latest_amcl_time = None
        # Pair each AMCL map-frame yaw with the odometry yaw observed at the
        # same callback. This lets visual docking track map->odom corrections
        # without losing the smooth, high-rate relative odometry signal.
        self._latest_amcl_odom_yaw = None
        self._latest_odom_yaw = None
        self._latest_odom_time = None
        self._image_count = 0
        self._last_mask_pixels = 0
        self._front_obstacle = float('inf')
        self._cancel_requested = threading.Event()
        self._service_group = ReentrantCallbackGroup()
        self._sensor_group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 10)
        self.create_subscription(
            Image, str(self.get_parameter('image_topic').value),
            self._image_callback, qos_profile_sensor_data, callback_group=self._sensor_group)
        amcl_pose_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose',
            self._amcl_callback, amcl_pose_qos, callback_group=self._sensor_group)
        self.create_subscription(
            Odometry, '/odom', self._odom_callback,
            qos_profile_sensor_data, callback_group=self._sensor_group)
        self.create_subscription(
            LaserScan, str(self.get_parameter('scan_topic').value),
            self._scan_callback, qos_profile_sensor_data, callback_group=self._sensor_group)
        self.create_subscription(
            String, str(self.get_parameter('cancel_topic').value),
            self._cancel_callback, 10, callback_group=self._sensor_group)
        self.create_service(
            DockStation, str(self.get_parameter('dock_service').value),
            self._dock_callback, callback_group=self._service_group)
        self._camera_watchdog_timer = self.create_timer(5.0, self._camera_watchdog)
        self.get_logger().info(
            f'Visual docking ready; image_topic={self.get_parameter("image_topic").value} '
            'waiting for camera frames and yellow markers.')

    def _amcl_callback(self, message):
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        with self._lock:
            self._latest_amcl_yaw = yaw
            self._latest_amcl_time = time.monotonic()
            self._latest_amcl_odom_yaw = self._latest_odom_yaw

    def _odom_callback(self, message):
        q = message.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        with self._lock:
            self._latest_odom_yaw = yaw
            self._latest_odom_time = time.monotonic()

    def _camera_watchdog(self):
        with self._lock:
            count = self._image_count
            last = self._latest_image_time
            mask_pixels = self._last_mask_pixels
        publishers = self.get_publishers_info_by_topic(
            str(self.get_parameter('image_topic').value))
        age = 'never' if last is None else f'{time.monotonic() - last:.2f}s'
        if count == 0:
            self.get_logger().warning(
                f'[CAMERA_WAIT] frames=0 publishers={len(publishers)} '
                f'topic={self.get_parameter("image_topic").value}; '
                'verify Gazebo image plugin and ROS topic/QoS.')
        else:
            self.get_logger().info(
                f'[CAMERA_HEALTH] frames={count} last_frame_age={age} '
                f'yellow_mask_pixels={mask_pixels} publishers={len(publishers)}')

    def _image_callback(self, message):
        try:
            frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            # Keep CPU load low even when the Waffle Pi camera publishes HD frames.
            if frame.shape[1] > 640:
                height = max(1, int(frame.shape[0] * 640 / frame.shape[1]))
                frame = cv2.resize(frame, (640, height), interpolation=cv2.INTER_AREA)
            hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            # Yellow floor tape/paint under ordinary Gazebo lighting.
            mask = cv2.inRange(
                hsv, np.array([15, 65, 55], dtype=np.uint8),
                np.array([42, 255, 255], dtype=np.uint8))
            kernel = np.ones((5, 5), np.uint8)
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            candidates = []
            contour_stats = []
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < 60.0:
                    continue
                rect = cv2.minAreaRect(contour)
                width, height = rect[1]
                if min(width, height) < 3.0:
                    continue
                ratio = max(width, height) / max(1.0, min(width, height))
                contour_stats.append((area, ratio, width, height))
                if ratio < 1.0 or ratio > 12.0:
                    continue
                candidates.append((area, rect, contour))
            detection = None
            selected_ratio = 0.0
            if candidates:
                image_area = float(frame.shape[0] * frame.shape[1])
                target_area = float(self.get_parameter('target_area_fraction').value)
                # Several pads can be visible at once. Select the candidate whose
                # apparent size best matches the expected docking distance, rather
                # than blindly following the nearest/previous station marker.
                marker_area, rect, marker_contour = min(
                    candidates,
                    key=lambda item: abs(item[0] / image_area - target_area))
                (cx, cy), (rw, rh), rect_angle = rect
                # Convert minAreaRect's angle to the long-axis angle even when
                # OpenCV swaps the width and height dimensions.
                angle = float(rect_angle)
                if rw < rh:
                    angle += 90.0
                selected_ratio = max(rw, rh) / max(1.0, min(rw, rh))
                while angle > 90.0:
                    angle -= 180.0
                while angle < -90.0:
                    angle += 180.0
                detection = {
                    'lateral': (float(cx) - frame.shape[1] / 2.0)
                               / max(1.0, frame.shape[1] / 2.0),
                    'area': float(marker_area) / image_area,
                    'angle_deg': float(angle),
                }
            with self._lock:
                self._latest_detection = detection
                self._latest_frame = frame.copy()
                self._latest_image_time = time.monotonic()
                self._image_count += 1
                self._last_mask_pixels = int(cv2.countNonZero(mask))
                image_count = self._image_count
                mask_pixels = self._last_mask_pixels
            if image_count == 1:
                try:
                    directory = Path(str(self.get_parameter('debug_image_dir').value))
                    directory.mkdir(parents=True, exist_ok=True)
                    cv2.imwrite(str(directory / 'camera_first_frame.png'), frame)
                except Exception as exc:
                    self.get_logger().warning(f'Could not save first camera frame: {exc}')
            if image_count == 1 or image_count % 100 == 0:
                self.get_logger().info(
                    f'[CAMERA] frames={image_count} resolution={frame.shape[1]}x{frame.shape[0]} '
                    f'yellow_mask_pixels={mask_pixels} candidates={len(candidates)} '
                    f'detected={detection is not None}'
                    + (f' selected_ratio={selected_ratio:.2f}' if detection is not None else '')
                    + f' contours={[(round(a), round(r, 2), round(w, 1), round(h, 1)) for a, r, w, h in sorted(contour_stats, reverse=True)[:3]]}')
        except Exception as exc:
            self.get_logger().warning(f'Camera frame conversion failed: {exc}')

    def _save_debug_frame(self, station, suffix):
        with self._lock:
            frame = None if self._latest_frame is None else self._latest_frame.copy()
        if frame is None:
            return
        try:
            directory = Path(str(self.get_parameter('debug_image_dir').value))
            directory.mkdir(parents=True, exist_ok=True)
            safe_station = ''.join(
                char if char.isalnum() or char in ('-', '_') else '_'
                for char in station)
            cv2.imwrite(str(directory / f'{safe_station}_{suffix}.png'), frame)
        except Exception as exc:
            self.get_logger().warning(f'Could not save docking debug frame: {exc}')

    def _scan_callback(self, message):
        front = []
        for index, distance in enumerate(message.ranges):
            angle = message.angle_min + index * message.angle_increment
            if abs(angle) <= 0.45 and math.isfinite(distance):
                if message.range_min <= distance <= message.range_max:
                    front.append(float(distance))
        with self._lock:
            self._front_obstacle = min(front) if front else float('inf')

    def _cancel_callback(self, _message):
        self._cancel_requested.set()
        self._publish_stop()

    def _publish_stop(self):
        self.cmd_pub.publish(Twist())

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, value))

    def _dock_callback(self, request, response):
        station = request.station_name.strip() or 'unnamed'
        self._cancel_requested.clear()
        target_area = float(self.get_parameter('target_area_fraction').value)
        area_tol = float(self.get_parameter('area_tolerance').value)
        lateral_tol = float(self.get_parameter('lateral_tolerance').value)
        angle_tol = float(self.get_parameter('angle_tolerance_deg').value)
        target_yaw = float(request.target_yaw)
        stable_required = int(self.get_parameter('stable_frames').value)
        timeout = float(self.get_parameter('max_duration').value)
        camera_timeout = float(self.get_parameter('camera_timeout').value)
        kp_x = float(self.get_parameter('kp_lateral').value)
        kp_a = float(self.get_parameter('kp_angle').value)
        kp_area = float(self.get_parameter('kp_area').value)
        max_v = float(self.get_parameter('max_linear_speed').value)
        max_w = float(self.get_parameter('max_angular_speed').value)
        min_obstacle = float(self.get_parameter('minimum_obstacle_distance').value)

        started = time.monotonic()
        with self._lock:
            map_yaw_anchor = self._latest_amcl_yaw
            odom_yaw_anchor = self._latest_odom_yaw
            amcl_odom_yaw_anchor = self._latest_amcl_odom_yaw
            amcl_time_anchor = self._latest_amcl_time
            amcl_anchor_age = (
                None if amcl_time_anchor is None
                else time.monotonic() - amcl_time_anchor
            )
        # Start from a genuinely paired map/odom sample. Subsequent AMCL
        # corrections are blended into this continuous estimate rather than
        # replacing it abruptly on a single localization update.
        yaw_reference = map_yaw_anchor
        yaw_odom_reference = (
            amcl_odom_yaw_anchor
            if amcl_odom_yaw_anchor is not None else odom_yaw_anchor
        )
        last_amcl_time_seen = amcl_time_anchor
        stable_count = 0
        iterations = 0
        control_axis = None
        # Keep the axis selected when the other error was still in tolerance.
        # This prevents a 4-degree boundary crossing from reversing the command
        # while the selected axis is still outside its own acceptance band.
        latched_axis = None
        last_errors = (float('inf'), float('inf'), float('inf'))
        self.get_logger().info(
            f'[DOCK] start station={station} target_yaw={target_yaw:.4f} rad '
            f'amcl_yaw={map_yaw_anchor if map_yaw_anchor is not None else float("nan"):.4f} '
            f'odom_yaw={odom_yaw_anchor if odom_yaw_anchor is not None else float("nan"):.4f} '
            f'amcl_age={amcl_anchor_age if amcl_anchor_age is not None else float("inf"):.3f}s')
        self._save_debug_frame(station, 'start')
        try:
            while time.monotonic() - started < timeout:
                if self._cancel_requested.is_set():
                    response.message = f'Docking canceled at {station}.'
                    return response
                with self._lock:
                    detection = self._latest_detection
                    image_time = self._latest_image_time
                    obstacle = self._front_obstacle
                    odom_yaw = self._latest_odom_yaw
                    latest_amcl_yaw = self._latest_amcl_yaw
                    latest_amcl_time = self._latest_amcl_time
                    latest_amcl_odom_yaw = self._latest_amcl_odom_yaw
                if image_time is None or time.monotonic() - image_time > camera_timeout:
                    self._publish_stop()
                    stable_count = 0
                    time.sleep(0.1)
                    continue
                if (yaw_reference is None
                        or yaw_odom_reference is None
                        or odom_yaw is None):
                    self._publish_stop()
                    stable_count = 0
                    time.sleep(0.1)
                    continue
                # Integrate odometry continuously from the last map-frame yaw
                # anchor. AMCL can publish discrete map->odom corrections that
                # jump several degrees in one frame; applying those corrections
                # directly can switch the visual controller between axes and
                # create a lateral limit cycle. Blend each new correction into
                # the continuous estimate, with a per-update rate limit.
                wrap_angle = lambda value: math.atan2(
                    math.sin(value), math.cos(value))
                current_yaw = yaw_reference + wrap_angle(
                    odom_yaw - yaw_odom_reference)
                amcl_step_deg = 0.0
                if (latest_amcl_yaw is not None
                        and latest_amcl_odom_yaw is not None
                        and latest_amcl_time is not None
                        and latest_amcl_time != last_amcl_time_seen):
                    amcl_based_yaw = latest_amcl_yaw + wrap_angle(
                        odom_yaw - latest_amcl_odom_yaw)
                    correction = wrap_angle(amcl_based_yaw - current_yaw)
                    applied_correction = self._clamp(
                        0.10 * correction, math.radians(0.35))
                    current_yaw += applied_correction
                    yaw_reference = current_yaw
                    yaw_odom_reference = odom_yaw
                    last_amcl_time_seen = latest_amcl_time
                    amcl_step_deg = math.degrees(applied_correction)
                yaw_source = (
                    'filtered_amcl+odom'
                    if latest_amcl_yaw is not None
                    and latest_amcl_odom_yaw is not None
                    else 'start_anchor+odom'
                )
                if obstacle < min_obstacle:
                    self._publish_stop()
                    response.message = (
                        f'Docking safety stop at {station}: obstacle '
                        f'{obstacle:.3f} m is closer than {min_obstacle:.3f} m.')
                    return response
                if detection is None:
                    self._publish_stop()
                    stable_count = 0
                    time.sleep(0.1)
                    continue

                lateral = detection['lateral']
                area_error = target_area - detection['area']
                heading_error = math.atan2(
                    math.sin(target_yaw - current_yaw),
                    math.cos(target_yaw - current_yaw),
                )
                angle_deg = math.degrees(heading_error)
                last_errors = (lateral, area_error, angle_deg)
                iterations += 1
                aligned = (
                    abs(lateral) <= lateral_tol
                    and abs(area_error) <= area_tol
                    and abs(angle_deg) <= angle_tol)
                if aligned:
                    stable_count += 1
                    self._publish_stop()
                else:
                    stable_count = 0
                    linear = self._clamp(kp_area * area_error, max_v)
                    # When only one angular error is outside tolerance, correct
                    # that axis alone. This prevents an in-tolerance heading term
                    # from cancelling lateral centering near the acceptance band.
                    # When both axes are out of tolerance, retain the coupled
                    # controller used by the successful three-station run; escape
                    # only if the two terms nearly cancel into a zero command.
                    heading_term = kp_a * heading_error
                    lateral_term = -kp_x * lateral
                    heading_ratio = abs(angle_deg) / max(angle_tol, 1e-6)
                    lateral_ratio = abs(lateral) / max(lateral_tol, 1e-6)

                    if lateral_ratio > 1.0 and heading_ratio <= 1.0:
                        angular = self._clamp(lateral_term, max_w)
                        control_axis = 'lateral_only'
                        latched_axis = 'lateral'
                    elif heading_ratio > 1.0 and lateral_ratio <= 1.0:
                        angular = self._clamp(heading_term, max_w)
                        control_axis = 'heading_only'
                        latched_axis = 'heading'
                    elif heading_ratio > 1.0 and lateral_ratio > 1.0:
                        # If one axis was selected while the other was in-band,
                        # keep correcting that axis until it reaches its own
                        # tolerance. Do not let the other error crossing its
                        # boundary reverse the angular command every frame.
                        if latched_axis == 'lateral':
                            angular = self._clamp(lateral_term, max_w)
                            control_axis = 'lateral_latched'
                        elif latched_axis == 'heading':
                            angular = self._clamp(heading_term, max_w)
                            control_axis = 'heading_latched'
                        else:
                            angular = self._clamp(
                                heading_term + lateral_term, max_w)
                            control_axis = 'coupled'
                            if abs(angular) < 0.01:
                                # Avoid a false equilibrium when both errors are
                                # out of band and their terms nearly cancel.
                                if lateral_ratio >= heading_ratio:
                                    latched_axis = 'lateral'
                                    angular = self._clamp(lateral_term, max_w)
                                    control_axis = 'lateral_escape_latched'
                                else:
                                    latched_axis = 'heading'
                                    angular = self._clamp(heading_term, max_w)
                                    control_axis = 'heading_escape_latched'
                    else:
                        # Both angular errors are within tolerance. Do not rotate
                        # just because area error still requires a linear motion.
                        angular = 0.0
                        control_axis = 'within_angular_tolerances'
                        latched_axis = None
                    command = Twist()
                    command.linear.x = linear
                    command.angular.z = angular
                    self.cmd_pub.publish(command)

                self.get_logger().info(
                    f'[DOCK_ERROR] station={station} iteration={iterations} '
                    f'lateral={lateral:.4f} area_error={area_error:.4f} '
                    f'heading_error_deg={angle_deg:.2f} control={control_axis if not aligned else "hold"} '
                    f'cmd_w={command.angular.z if not aligned else 0.0:.4f} '
                    f'odom_yaw={odom_yaw:.4f} yaw_source={yaw_source} '
                    f'amcl_step_deg={amcl_step_deg:.3f} stable={stable_count}')
                if stable_count >= stable_required:
                    self._publish_stop()
                    response.success = True
                    response.lateral_error = float(lateral)
                    response.area_error = float(area_error)
                    response.angle_error_deg = float(angle_deg)
                    response.iterations = iterations
                    response.message = (
                        f'Docking aligned at {station}: stable for '
                        f'{stable_required} frames.')
                    self.get_logger().info(
                        f'[DOCK] success station={station} iterations={iterations}')
                    self._save_debug_frame(station, 'success')
                    return response
                time.sleep(0.10)

            self._save_debug_frame(station, 'timeout')
            response.message = (
                f'Docking timed out at {station}; last errors: '
                f'lateral={last_errors[0]:.4f}, area={last_errors[1]:.4f}, '
                f'angle={last_errors[2]:.2f} deg.')
            return response
        finally:
            self._publish_stop()

    def destroy_node(self):
        if rclpy.ok():
            self._publish_stop()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisualDockingNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
