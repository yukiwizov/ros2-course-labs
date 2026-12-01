#!/usr/bin/env python3
"""Waypoint patrol action server with keyboard-teleop mode switching."""

import math
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from patrol_interfaces.action import Patrol
from patrol_interfaces.srv import SwitchMode


def yaw_from_quaternion(q):
    """Return planar yaw from a geometry_msgs Quaternion."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def clamp(value, low, high):
    return max(low, min(high, value))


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
        self.declare_parameter('angular_gain', 1.8)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('position_tolerance', 0.12)
        self.declare_parameter('odom_timeout', 2.0)
        self.declare_parameter('teleop_timeout', 0.5)

        p = self.get_parameter
        self.linear_speed = float(p('linear_speed').value)
        self.angular_gain = float(p('angular_gain').value)
        self.max_angular_speed = float(p('max_angular_speed').value)
        self.position_tolerance = float(p('position_tolerance').value)
        self.odom_timeout = float(p('odom_timeout').value)
        self.teleop_timeout = float(p('teleop_timeout').value)

        self._lock = threading.RLock()
        self._keyboard_mode = False
        self._goal_active = False
        self._pose = None
        self._yaw = 0.0
        self._last_odom_time = None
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
            self._pose = msg.pose.pose
            self._yaw = yaw_from_quaternion(msg.pose.pose.orientation)
            self._last_odom_time = time.monotonic()

    def teleop_callback(self, msg):
        with self._lock:
            if not self._keyboard_mode:
                return
            self._last_teleop_time = time.monotonic()
            self.cmd_pub.publish(msg)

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
            if self._keyboard_mode:
                self.get_logger().warning(
                    'Rejected patrol goal while keyboard mode is active.')
                return GoalResponse.REJECT
            if self._goal_active:
                self.get_logger().warning(
                    'Rejected patrol goal: another goal is already active.')
                return GoalResponse.REJECT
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
                        yaw = self._yaw

                    if keyboard_mode:
                        goal_handle.abort()
                        result.success = False
                        result.message = (
                            'Patrol interrupted: keyboard mode enabled.')
                        return result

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
                        feedback.reached_point = target
                        feedback.status = (
                            f'Reached waypoint {index + 1}/{len(points)}')
                        goal_handle.publish_feedback(feedback)
                        break

                    desired_yaw = math.atan2(dy, dx)
                    yaw_error = math.atan2(
                        math.sin(desired_yaw - yaw),
                        math.cos(desired_yaw - yaw))

                    command = Twist()
                    command.angular.z = clamp(
                        self.angular_gain * yaw_error,
                        -self.max_angular_speed, self.max_angular_speed)
                    if abs(yaw_error) < 0.65:
                        command.linear.x = min(
                            self.linear_speed, 0.6 * distance)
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

        mode_msg = String()
        mode_msg.data = 'keyboard' if keyboard_mode else 'automatic'
        self.mode_pub.publish(mode_msg)

        if pose is not None:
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
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
