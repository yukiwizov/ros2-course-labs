#!/usr/bin/env python3
"""Repeat visual docking and measure map poses from AMCL + live odometry.

AMCL may not publish a new pose for small visual-servo corrections because its
motion update thresholds exceed the docking movements. The evaluator retains
the latest AMCL map pose, derives map->odom from time-matched odometry, then
composes that localization anchor with live odometry at docking completion.
"""
import argparse
import csv
import math
import time
from collections import deque
from pathlib import Path

import cv2
import rclpy
from action_msgs.msg import GoalStatus
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile,
    QoSReliabilityPolicy, qos_profile_sensor_data,
)
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseWithCovarianceStamped

from inspection_interfaces.srv import DockStation


def yaw_from_quaternion(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_delta(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class RepeatabilityRunner(Node):
    def __init__(self, output_dir):
        super().__init__(
            'docking_repeatability_runner',
            parameter_overrides=[Parameter('use_sim_time', value=True)],
            automatically_declare_parameters_from_overrides=True,
        )
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.bridge = CvBridge()
        self.latest_pose_message = None
        self.latest_odom_message = None
        self.odom_history = deque(maxlen=2000)
        self.map_to_odom = None
        self.latest_image = None
        self.last_dock_start_odom_stamp_ns = None
        self.nav_client = ActionClient(
            self, NavigateToPose, '/navigate_to_pose')
        self.dock_client = self.create_client(
            DockStation, '/inspection/dock')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        amcl_pose_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose',
            self._pose_callback, amcl_pose_qos)
        self.create_subscription(
            Odometry, '/odom', self._odom_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            Image, '/camera/image_raw', self._image_callback,
            qos_profile_sensor_data)

    @staticmethod
    def _stamp_ns(stamp):
        return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)

    @staticmethod
    def _wrap_angle(value):
        return math.atan2(math.sin(value), math.cos(value))

    def _pose_callback(self, message):
        self.latest_pose_message = message
        self._update_map_to_odom()

    def _odom_callback(self, message):
        self.latest_odom_message = message
        self.odom_history.append(message)
        self._update_map_to_odom()

    def _update_map_to_odom(self):
        """Derive map->odom from an AMCL pose and time-matched odometry pose."""
        amcl = self.latest_pose_message
        if amcl is None or not self.odom_history:
            return
        amcl_frame = (amcl.header.frame_id or '').lstrip('/')
        if amcl_frame and amcl_frame != 'map':
            return
        amcl_stamp_ns = self._stamp_ns(amcl.header.stamp)
        odom_message = min(
            self.odom_history,
            key=lambda item: abs(self._stamp_ns(item.header.stamp) - amcl_stamp_ns),
        )
        odom_frame = (odom_message.header.frame_id or '').lstrip('/')
        if odom_frame and odom_frame != 'odom':
            return
        child_frame = odom_message.child_frame_id.lstrip('/')
        if child_frame and child_frame not in ('base_footprint', 'base_link'):
            return
        odom_stamp_ns = self._stamp_ns(odom_message.header.stamp)
        match_delta_s = abs(odom_stamp_ns - amcl_stamp_ns) / 1e9
        if match_delta_s > 0.15:
            return

        map_pose = amcl.pose.pose
        odom_pose = odom_message.pose.pose
        map_yaw = yaw_from_quaternion(map_pose.orientation)
        odom_yaw = yaw_from_quaternion(odom_pose.orientation)
        transform_yaw = self._wrap_angle(map_yaw - odom_yaw)
        cos_yaw = math.cos(transform_yaw)
        sin_yaw = math.sin(transform_yaw)
        rotated_odom_x = (
            cos_yaw * odom_pose.position.x - sin_yaw * odom_pose.position.y)
        rotated_odom_y = (
            sin_yaw * odom_pose.position.x + cos_yaw * odom_pose.position.y)
        self.map_to_odom = {
            'x': float(map_pose.position.x - rotated_odom_x),
            'y': float(map_pose.position.y - rotated_odom_y),
            'yaw': float(transform_yaw),
            'amcl_stamp_ns': amcl_stamp_ns,
            'odom_stamp_ns': odom_stamp_ns,
            'match_delta_s': match_delta_s,
        }

    def _image_callback(self, message):
        try:
            frame = self.bridge.imgmsg_to_cv2(
                message, desired_encoding='bgr8')
            if frame.shape[1] > 640:
                height = max(1, int(frame.shape[0] * 640 / frame.shape[1]))
                frame = cv2.resize(
                    frame, (640, height), interpolation=cv2.INTER_AREA)
            self.latest_image = frame
        except Exception as exc:
            self.get_logger().warning(f'Image conversion failed: {exc}')

    def _wait_future(self, future, timeout, label):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError(f'Timed out waiting for {label}.')
        result = future.result()
        if result is None:
            raise RuntimeError(f'{label} returned no result.')
        return result

    def navigate(self, x, y, yaw, label):
        if not self.nav_client.wait_for_server(timeout_sec=30.0):
            raise RuntimeError('Nav2 /navigate_to_pose action server unavailable.')
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        handle = self._wait_future(
            self.nav_client.send_goal_async(goal), 30.0,
            f'Nav2 goal acceptance ({label})')
        if not handle.accepted:
            raise RuntimeError(f'Nav2 rejected goal {label}.')
        result = self._wait_future(
            handle.get_result_async(), 120.0, f'Nav2 goal result ({label})')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(
                f'Nav2 goal {label} finished with status {result.status}.')
        self.get_logger().info(f'[REPEATABILITY] Nav2 reached {label}.')

    def capture_image(self, filename):
        deadline = time.monotonic() + 5.0
        while self.latest_image is None and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.latest_image is None:
            raise RuntimeError('No camera image available for evidence capture.')
        path = self.output_dir / filename
        if not cv2.imwrite(str(path), self.latest_image):
            raise RuntimeError(f'Could not write camera image: {path}')
        return path

    def capture_pose(self, after_odom_stamp_ns=None):
        """Return map pose from latest AMCL map->odom plus live odometry."""
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            odom = self.latest_odom_message
            transform = self.map_to_odom
            if odom is not None and transform is not None:
                odom_stamp_ns = self._stamp_ns(odom.header.stamp)
                now_ns = self.get_clock().now().nanoseconds
                odom_age_s = max(0.0, (now_ns - odom_stamp_ns) / 1e9)
                anchor_age_s = max(
                    0.0, (now_ns - transform['amcl_stamp_ns']) / 1e9)
                is_new = (
                    after_odom_stamp_ns is None
                    or odom_stamp_ns > after_odom_stamp_ns
                )
                if is_new and odom_age_s <= 1.0 and anchor_age_s <= 60.0:
                    odom_pose = odom.pose.pose
                    cos_yaw = math.cos(transform['yaw'])
                    sin_yaw = math.sin(transform['yaw'])
                    map_x = (
                        transform['x']
                        + cos_yaw * odom_pose.position.x
                        - sin_yaw * odom_pose.position.y
                    )
                    map_y = (
                        transform['y']
                        + sin_yaw * odom_pose.position.x
                        + cos_yaw * odom_pose.position.y
                    )
                    map_yaw = self._wrap_angle(
                        transform['yaw'] + yaw_from_quaternion(odom_pose.orientation))
                    return (
                        float(map_x), float(map_y), float(map_yaw),
                        odom_stamp_ns, odom_age_s,
                        transform['amcl_stamp_ns'], anchor_age_s,
                        transform['match_delta_s'],
                    )
            rclpy.spin_once(self, timeout_sec=0.1)

        if self.latest_odom_message is None:
            raise RuntimeError('No /odom message received while measuring docking pose.')
        if self.map_to_odom is None:
            raise RuntimeError(
                'Could not derive map->odom from a time-matched /amcl_pose and /odom pair.')
        transform = self.map_to_odom
        raise RuntimeError(
            'No fresh post-docking odometry pose was available within 5 seconds '
            f'(AMCL anchor age={(self.get_clock().now().nanoseconds - transform["amcl_stamp_ns"]) / 1e9:.2f}s).'
        )

    def dock(self, station, target_yaw, allow_failure=False):
        deadline = time.monotonic() + 10.0
        while not self.dock_client.wait_for_service(timeout_sec=0.25):
            if time.monotonic() >= deadline:
                raise RuntimeError('Visual docking service /inspection/dock unavailable.')
        # Save the current odometry stamp; capture_pose() will require a
        # later sample and compose it with the latest AMCL-derived map->odom.
        pose_deadline = time.monotonic() + 5.0
        while (self.latest_odom_message is None or self.map_to_odom is None) and time.monotonic() < pose_deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if self.latest_odom_message is None:
            raise RuntimeError('No odometry received before visual docking.')
        if self.map_to_odom is None:
            raise RuntimeError(
                'No time-matched AMCL/odometry localization anchor available before docking.')
        self.last_dock_start_odom_stamp_ns = self._stamp_ns(
            self.latest_odom_message.header.stamp)

        request = DockStation.Request()
        request.station_name = station
        request.target_yaw = float(target_yaw)
        response = self._wait_future(
            self.dock_client.call_async(request), 45.0,
            f'visual docking at {station}')
        if not response.success and not allow_failure:
            raise RuntimeError(
                f'Visual docking failed at {station}: {response.message}')
        return response

    def dock_with_recovery(self, station, target_yaw, recovery_attempts):
        """Mirror scheduler.py: retry the docking service in-place after failure."""
        failures = []
        for attempt in range(recovery_attempts + 1):
            response = self.dock(station, target_yaw, allow_failure=True)
            if response.success:
                return response, attempt + 1, failures
            failures.append(response.message)
            if attempt < recovery_attempts:
                self.get_logger().warning(
                    f'[REPEATABILITY] docking attempt {attempt + 1} failed at '
                    f'{station}; retrying in-place as the scheduler does: '
                    f'{response.message}')
        return response, recovery_attempts + 1, failures

    def perturb_robot(self):
        # Deterministic low-speed disturbance: rotate in place, then creep forward.
        rotate = Twist()
        rotate.angular.z = 0.25
        self._publish_for(rotate, 1.0)
        forward = Twist()
        forward.linear.x = 0.05
        self._publish_for(forward, 1.5)
        self.cmd_pub.publish(Twist())
        time.sleep(0.2)

    def _publish_for(self, command, duration):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            self.cmd_pub.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)
        self.cmd_pub.publish(Twist())

    def run_trials(self, args):
        rows = []
        reference_poses = []
        # Establish a deterministic approach pose before the first trial too.
        # The scheduler may have returned near (but not exactly at) its initial
        # AMCL pose after the preceding three-station task.
        self.navigate(
            args.staging_x, args.staging_y, args.staging_yaw,
            'staging-before-trial-1')
        for trial in range(1, args.trials + 1):
            self.navigate(args.x, args.y, args.yaw, f'{args.station}-trial-{trial}')
            self.capture_image(f'trial_{trial:02d}_before.png')
            response, attempts, failed_attempts = self.dock_with_recovery(
                args.station, args.yaw, args.recovery_attempts)
            if not response.success:
                raise RuntimeError(
                    f'Visual docking failed at {args.station} after {attempts} '
                    f'attempt(s): {response.message}')
            self.capture_image(f'trial_{trial:02d}_after.png')
            (
                x, y, yaw, odom_stamp_ns, odom_age_s,
                amcl_anchor_stamp_ns, amcl_anchor_age_s, anchor_match_delta_s,
            ) = self.capture_pose(
                after_odom_stamp_ns=self.last_dock_start_odom_stamp_ns)
            row = {
                'trial': trial,
                'kind': 'repeat',
                'success': response.success,
                'x': x,
                'y': y,
                'yaw_rad': yaw,
                'pose_source': 'amcl_map_to_odom_plus_live_odom',
                'odom_stamp_ns': odom_stamp_ns,
                'odom_age_s': odom_age_s,
                'amcl_anchor_stamp_ns': amcl_anchor_stamp_ns,
                'amcl_anchor_age_s': amcl_anchor_age_s,
                'anchor_match_delta_s': anchor_match_delta_s,
                'lateral_error': response.lateral_error,
                'area_error': response.area_error,
                'angle_error_deg': response.angle_error_deg,
                'iterations': response.iterations,
                'dock_attempts': attempts,
                'failed_attempts': len(failed_attempts),
                'failure_messages': ' | '.join(failed_attempts),
            }
            rows.append(row)
            reference_poses.append((x, y, yaw))
            self.get_logger().info(
                f'[REPEATABILITY] trial={trial} pose=({x:.3f},{y:.3f},{yaw:.3f})')
            if trial < args.trials:
                self.navigate(
                    args.staging_x, args.staging_y, args.staging_yaw,
                    f'staging-after-trial-{trial}')

        self.perturb_robot()
        self.capture_image('perturbation_before.png')
        # Re-establish a clean, repeatable approach after the disturbance.
        # A direct goal to the docking pose can leave Nav2 at the edge of the
        # visual servo capture basin; the scheduler's normal workflow also
        # approaches stations from a staging corridor.
        self.navigate(
            args.staging_x, args.staging_y, args.staging_yaw,
            'staging-after-perturbation')
        self.navigate(args.x, args.y, args.yaw, 'after-perturbation')
        self.capture_image('perturbation_at_predock.png')
        response, recovery_attempts_used, recovery_failures = self.dock_with_recovery(
            args.station, args.yaw, args.recovery_attempts)
        if not response.success:
            raise RuntimeError(
                f'Visual docking after perturbation failed at {args.station} '
                f'after {recovery_attempts_used} attempt(s): {response.message}')
        self.capture_image('perturbation_after.png')
        (
            x, y, yaw, odom_stamp_ns, odom_age_s,
            amcl_anchor_stamp_ns, amcl_anchor_age_s, anchor_match_delta_s,
        ) = self.capture_pose(
            after_odom_stamp_ns=self.last_dock_start_odom_stamp_ns)
        rows.append({
            'trial': args.trials + 1,
            'kind': 'perturbed_recovery',
            'success': response.success,
            'x': x,
            'y': y,
            'yaw_rad': yaw,
            'pose_source': 'amcl_map_to_odom_plus_live_odom',
            'odom_stamp_ns': odom_stamp_ns,
            'odom_age_s': odom_age_s,
            'amcl_anchor_stamp_ns': amcl_anchor_stamp_ns,
            'amcl_anchor_age_s': amcl_anchor_age_s,
            'anchor_match_delta_s': anchor_match_delta_s,
            'lateral_error': response.lateral_error,
            'area_error': response.area_error,
            'angle_error_deg': response.angle_error_deg,
            'iterations': response.iterations,
            'dock_attempts': recovery_attempts_used,
            'failed_attempts': len(recovery_failures),
            'failure_messages': ' | '.join(recovery_failures),
        })

        csv_path = self.output_dir / 'docking_repeatability.csv'
        with csv_path.open('w', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

        mean_x = sum(p[0] for p in reference_poses) / len(reference_poses)
        mean_y = sum(p[1] for p in reference_poses) / len(reference_poses)
        mean_yaw = math.atan2(
            sum(math.sin(p[2]) for p in reference_poses),
            sum(math.cos(p[2]) for p in reference_poses),
        )
        max_position_spread = max(
            math.hypot(a[0] - b[0], a[1] - b[1])
            for i, a in enumerate(reference_poses)
            for b in reference_poses[i + 1:]
        ) if len(reference_poses) > 1 else 0.0
        max_yaw_spread = max(
            abs(angle_delta(a[2], b[2]))
            for i, a in enumerate(reference_poses)
            for b in reference_poses[i + 1:]
        ) if len(reference_poses) > 1 else 0.0
        recovery_position_error = math.hypot(x - mean_x, y - mean_y)
        recovery_yaw_error = abs(angle_delta(yaw, mean_yaw))
        passed = (
            max_position_spread <= args.position_tolerance
            and max_yaw_spread <= math.radians(args.yaw_tolerance_deg)
            and recovery_position_error <= args.position_tolerance
            and recovery_yaw_error <= math.radians(args.yaw_tolerance_deg)
        )
        metrics = (
            f'repeatability={"PASS" if passed else "FAIL"}\n'
            f'trials={args.trials}\n'
            f'max_position_spread_m={max_position_spread:.4f}\n'
            f'max_yaw_spread_deg={math.degrees(max_yaw_spread):.3f}\n'
            f'perturbed_recovery_position_error_m={recovery_position_error:.4f}\n'
            f'perturbed_recovery_yaw_error_deg={math.degrees(recovery_yaw_error):.3f}\n'
            f'position_tolerance_m={args.position_tolerance:.3f}\n'
            f'yaw_tolerance_deg={args.yaw_tolerance_deg:.2f}\n'
            'pose_source=amcl_map_to_odom_plus_live_odom\n'
            'max_odom_age_s=1.000\n'
            'max_amcl_anchor_age_s=60.000\n'
            'max_anchor_time_match_delta_s=0.150\n'
        )
        (self.output_dir / 'docking_repeatability_metrics.txt').write_text(
            metrics, encoding='utf-8')
        print(metrics, end='')
        if not passed:
            raise RuntimeError('Docking repeatability or perturbed recovery exceeded tolerance.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--station', default='A')
    parser.add_argument('--x', type=float, default=-1.5)
    parser.add_argument('--y', type=float, default=-1.5)
    parser.add_argument('--yaw', type=float, default=1.5707963)
    parser.add_argument('--staging-x', type=float, default=-1.5)
    parser.add_argument('--staging-y', type=float, default=-1.5)
    parser.add_argument('--staging-yaw', type=float, default=1.5707963)
    parser.add_argument('--restore-x', type=float, default=-2.0)
    parser.add_argument('--restore-y', type=float, default=-0.5)
    parser.add_argument('--restore-yaw', type=float, default=0.0)
    parser.add_argument('--trials', type=int, default=3)
    parser.add_argument(
        '--recovery-attempts', type=int, default=1,
        help='extra in-place docking retries per trial (matches scheduler.py)')
    parser.add_argument('--position-tolerance', type=float, default=0.15)
    parser.add_argument('--yaw-tolerance-deg', type=float, default=10.0)
    parser.add_argument('--output-dir', default='/tmp/inspection_evidence/docking_repeatability')
    args = parser.parse_args()
    if args.trials < 2:
        parser.error('--trials must be at least 2 for repeatability comparison')
    if args.recovery_attempts < 0:
        parser.error('--recovery-attempts must be non-negative')

    rclpy.init()
    node = RepeatabilityRunner(args.output_dir)
    try:
        node.run_trials(args)
    finally:
        # The repeatability test must not leave the robot displaced from the
        # scheduler's startup pose, even when a docking trial fails.
        try:
            node.navigate(
                args.restore_x, args.restore_y, args.restore_yaw,
                'restore-scheduler-start')
        except Exception as exc:
            node.get_logger().error(
                f'[REPEATABILITY] Could not restore staging pose: {exc}')
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
