#!/usr/bin/env python3
"""Waypoint patrol action server with keyboard-teleop mode switching."""

import math
import signal
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from patrol_interfaces.action import Patrol
from patrol_interfaces.srv import SwitchMode


def planar_velocity_to_target(dx, dy, speed, tolerance):
    """Return constant-magnitude planar velocity, or zero inside tolerance."""
    distance = math.hypot(dx, dy)
    command = Twist()
    if distance > tolerance:
        command.linear.x = speed * dx / distance
        command.linear.y = speed * dy / distance
    return command


def planar_distance(x1, y1, x2, y2):
    """Euclidean distance between two positions in the course's 2-D model."""
    return math.hypot(x2 - x1, y2 - y1)


class PatrolNode(Node):
    def __init__(self):
        super().__init__('patrol_node')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('teleop_topic', '/teleop/cmd_vel')
        self.declare_parameter('pose_topic', '/patrol/pose')
        self.declare_parameter('mode_topic', '/patrol/mode')
        self.declare_parameter('action_name', 'patrol')
        self.declare_parameter('mode_service', 'switch_mode')
        self.declare_parameter('linear_speed', 0.18)
        self.declare_parameter('position_tolerance', 0.12)
        self.declare_parameter('odom_timeout', 2.0)
        self.declare_parameter('teleop_timeout', 0.5)

        p = self.get_parameter
        self.linear_speed = float(p('linear_speed').value)
        self.position_tolerance = float(p('position_tolerance').value)
        self.odom_timeout = float(p('odom_timeout').value)
        self.teleop_timeout = float(p('teleop_timeout').value)

        self._lock = threading.RLock()
        self._keyboard_mode = False
        self._goal_active = False
        self._pose = None
        self._last_odom_time = None
        self._total_distance = 0.0
        self._last_teleop_time = None

        group = ReentrantCallbackGroup()
        self.cmd_pub = self.create_publisher(
            Twist, str(p('cmd_vel_topic').value), 10)
        self.pose_pub = self.create_publisher(
            PoseStamped, str(p('pose_topic').value), 10)
        self.mode_pub = self.create_publisher(
            String, str(p('mode_topic').value), 10)

        self.create_subscription(
            Odometry, str(p('odom_topic').value), self.odom_callback, 10,
            callback_group=group)
        self.create_subscription(
            Twist, str(p('teleop_topic').value), self.teleop_callback, 10,
            callback_group=group)

        self.mode_service = self.create_service(
            SwitchMode, str(p('mode_service').value), self.switch_mode,
            callback_group=group)
        self.action_server = ActionServer(
            self, Patrol, str(p('action_name').value),
            execute_callback=self.execute_patrol,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=group)

        self.status_timer = self.create_timer(
            1.0, self.publish_status, callback_group=group)
        self.watchdog_timer = self.create_timer(
            0.1, self.watchdog, callback_group=group)

        self.get_logger().info(
            'Patrol node ready. Use /switch_mode and the patrol action.')

    def odom_callback(self, msg):
        with self._lock:
            new_pose = msg.pose.pose
            if self._pose is not None and self._last_odom_time is not None:
                elapsed = time.monotonic() - self._last_odom_time
                if elapsed <= self.odom_timeout:
                    self._total_distance += planar_distance(
                        self._pose.position.x, self._pose.position.y,
                        new_pose.position.x, new_pose.position.y)
            self._pose = new_pose
            self._last_odom_time = time.monotonic()

    def teleop_callback(self, msg):
        with self._lock:
            if not self._keyboard_mode:
                return
            self._last_teleop_time = time.monotonic()
            planar_command = Twist()
            planar_command.linear.x = msg.linear.x
            planar_command.linear.y = msg.linear.y
            self.cmd_pub.publish(planar_command)

    def switch_mode(self, request, response):
        with self._lock:
            self._keyboard_mode = bool(request.keyboard_control)
            self._last_teleop_time = None
            mode = 'keyboard' if self._keyboard_mode else 'automatic'
            # Clear any command from the previous controller on every switch.
            self.publish_stop()
        response.message = f'Control mode switched to {mode}.'
        self.get_logger().info(response.message)
        return response

    def goal_callback(self, goal_request):
        if not goal_request.points:
            self.get_logger().warning('Rejected patrol goal: no waypoints.')
            return GoalResponse.REJECT
        with self._lock:
            if self._goal_active:
                self.get_logger().warning(
                    'Rejected patrol goal: another goal is already active.')
                return GoalResponse.REJECT
            # Every accepted patrol goal starts in automatic mode.
            self._keyboard_mode = False
            self._last_teleop_time = None
            self.publish_stop()
            # Reserve the controller before accepting, preventing two action
            # executions from publishing competing velocity commands.
            self._goal_active = True
        return GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def publish_stop(self):
        self.cmd_pub.publish(Twist())

    def odom_is_fresh(self):
        with self._lock:
            stamp = self._last_odom_time
        return stamp is not None and (
            time.monotonic() - stamp) <= self.odom_timeout

    def execute_patrol(self, goal_handle):
        result = Patrol.Result()
        feedback = Patrol.Feedback()
        points = list(goal_handle.request.points)

        try:
            if not self.odom_is_fresh():
                goal_handle.abort()
                result.success = False
                result.message = (
                    'No fresh odometry; patrol aborted for safety.')
                return result

            self.get_logger().info(
                f'Starting patrol with {len(points)} waypoints.')
            for index, target in enumerate(points):
                while rclpy.ok():
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                        result.success = False
                        result.message = 'Patrol canceled.'
                        return result

                    with self._lock:
                        keyboard_mode = self._keyboard_mode
                        pose = self._pose

                    # Manual control pauses waypoint progress; the action stays
                    # active and resumes from the current odometry on auto mode.
                    if keyboard_mode:
                        time.sleep(0.05)
                        continue

                    if pose is None or not self.odom_is_fresh():
                        goal_handle.abort()
                        result.success = False
                        result.message = (
                            'Odometry timed out; robot stopped.')
                        return result

                    dx = target.x - pose.position.x
                    dy = target.y - pose.position.y
                    distance = math.hypot(dx, dy)

                    if distance <= self.position_tolerance:
                        feedback.reached_index = index
                        feedback.point_arrived = target
                        feedback.status = (
                            f'Reached waypoint {index + 1}/{len(points)}')
                        goal_handle.publish_feedback(feedback)
                        break

                    command = planar_velocity_to_target(
                        dx, dy, self.linear_speed, self.position_tolerance)
                    # Re-check mode under the same lock used by the service so
                    # an automatic command cannot race after manual takeover.
                    with self._lock:
                        if not self._keyboard_mode:
                            self.cmd_pub.publish(command)
                    time.sleep(0.05)

            goal_handle.succeed()
            result.success = True
            result.message = 'All patrol waypoints reached.'
            self.get_logger().info(result.message)
            return result
        finally:
            self.publish_stop()
            with self._lock:
                self._goal_active = False

    def publish_status(self):
        with self._lock:
            pose = self._pose
            keyboard_mode = self._keyboard_mode
            total_distance = self._total_distance

        mode_msg = String()
        mode_msg.data = 'keyboard' if keyboard_mode else 'automatic'
        self.mode_pub.publish(mode_msg)

        if pose is not None:
            self.get_logger().info(
                f'Position: x={pose.position.x:.3f}, y={pose.position.y:.3f}; '
                f'mode={"keyboard" if keyboard_mode else "automatic"}; '
                f'total_distance={total_distance:.3f} m')
            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = 'odom'
            pose_msg.pose = pose
            self.pose_pub.publish(pose_msg)

    def watchdog(self):
        if not self.odom_is_fresh():
            self.publish_stop()
            return

        with self._lock:
            keyboard_mode = self._keyboard_mode
            last_teleop = self._last_teleop_time

        if keyboard_mode and (
            last_teleop is None
            or time.monotonic() - last_teleop > self.teleop_timeout
        ):
            self.publish_stop()


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    def stop_before_shutdown(_signum, _frame):
        # Publish zero velocity while the ROS context is still valid. rclpy's
        # default SIGINT handler shuts the context down before finally runs.
        if rclpy.ok():
            node.publish_stop()
            rclpy.shutdown()

    signal.signal(signal.SIGINT, stop_before_shutdown)
    signal.signal(signal.SIGTERM, stop_before_shutdown)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        executor.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
