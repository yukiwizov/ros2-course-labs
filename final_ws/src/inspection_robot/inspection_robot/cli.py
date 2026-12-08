#!/usr/bin/env python3
"""Unified command-line client: submit, query status, and cancel inspection."""

import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from action_msgs.srv import CancelGoal
from rclpy.action import ActionClient
from rclpy.node import Node

from inspection_interfaces.action import Inspection
from inspection_interfaces.srv import RobotStatus


def parse_stations(specification, frame_id):
    """Parse 'name:x,y,yaw;name:x,y,yaw' into names and map-frame poses."""
    names = []
    poses = []
    for item in specification.split(';'):
        item = item.strip()
        if not item:
            continue
        try:
            name, coordinates = item.split(':', 1)
            values = [float(value.strip()) for value in coordinates.split(',')]
        except (ValueError, TypeError) as exc:
            raise ValueError(
                'Each station must be NAME:X,Y,YAW, separated by semicolons.') from exc
        if len(values) != 3 or not all(math.isfinite(value) for value in values):
            raise ValueError(f'Invalid station coordinates: {item}')
        name = name.strip()
        if not name:
            raise ValueError('Station names cannot be empty.')
        x, y, yaw = values
        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        names.append(name)
        poses.append(pose)
    if len(names) < 3:
        raise ValueError('At least three inspection stations are required.')
    if len(set(names)) != len(names):
        raise ValueError('Station names must be unique within one task.')
    return names, poses


class InspectionCLI(Node):
    def __init__(self):
        super().__init__('inspection_cli')
        self.action_client = ActionClient(self, Inspection, '/inspection')
        self.status_client = self.create_client(RobotStatus, '/inspection/status')
        self.cancel_client = self.create_client(
            CancelGoal, '/inspection/_action/cancel_goal')

    def wait_future(self, future, timeout=10.0):
        import time
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            raise TimeoutError('Timed out waiting for ROS response.')
        return future.result()

    def status(self, command):
        if not self.status_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('Status service /inspection/status is unavailable.')
        request = RobotStatus.Request()
        request.command = command
        response = self.wait_future(self.status_client.call_async(request))
        print(
            f'success={response.success} state={response.state} '
            f'accepting_tasks={response.accepting_tasks}\n{response.message}')
        return 0 if response.success else 1

    def cancel(self):
        if not self.cancel_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('Inspection action cancel service is unavailable.')
        request = CancelGoal.Request()
        # An all-zero UUID and zero timestamp request cancellation of all goals
        # on this action server, using the standard ROS 2 action protocol.
        request.goal_info.goal_id.uuid = [0] * 16
        request.goal_info.stamp.sec = 0
        request.goal_info.stamp.nanosec = 0
        response = self.wait_future(self.cancel_client.call_async(request))
        canceled = len(response.goals_canceling)
        print(f'Cancel request completed; goals_canceling={canceled}; '
              f'return_code={response.return_code}')
        return 0 if response.return_code == 0 else 1

    def submit(self, specification, frame_id):
        names, poses = parse_stations(specification, frame_id)
        stamp = self.get_clock().now().to_msg()
        for pose in poses:
            pose.header.stamp = stamp
        if not self.action_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Inspection action server is unavailable.')
        goal = Inspection.Goal()
        goal.station_names = names
        goal.station_poses = poses
        send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self.feedback)
        handle = self.wait_future(send_future, timeout=15.0)
        if handle is None or not handle.accepted:
            print('Inspection task rejected. Check scheduler status and AMCL pose.')
            return 2
        print(f'Inspection task accepted: {", ".join(names)}')
        result = self.wait_future(handle.get_result_async(), timeout=3600.0)
        print(f'summary: {result.result.summary}')
        for line in result.result.station_results:
            print(f'  - {line}')
        return 0 if result.result.success else 1

    @staticmethod
    def feedback(message):
        feedback = message.feedback
        print(
            f'[{feedback.state}] {feedback.completed_stations}/'
            f'{feedback.total_stations} {feedback.current_station}: '
            f'{feedback.detail}', flush=True)


def build_parser():
    parser = argparse.ArgumentParser(
        prog='inspection_cli',
        description='Submit and control autonomous inspection tasks.')
    subparsers = parser.add_subparsers(dest='command', required=True)
    submit = subparsers.add_parser('submit', help='submit an inspection task')
    submit.add_argument(
        '--stations', required=True,
        help='NAME:X,Y,YAW;NAME:X,Y,YAW;NAME:X,Y,YAW (map-frame coordinates)')
    submit.add_argument('--frame', default='map')
    status = subparsers.add_parser('status', help='query or set scheduler state')
    status.add_argument('operation', choices=['query', 'enable', 'disable'],
                        nargs='?', default='query')
    subparsers.add_parser('cancel', help='cancel all active inspection goals')
    return parser


def main(args=None):
    parsed, ros_args = build_parser().parse_known_args(args)
    rclpy.init(args=ros_args)
    node = InspectionCLI()
    try:
        if parsed.command == 'submit':
            return node.submit(parsed.stations, parsed.frame)
        if parsed.command == 'status':
            return node.status(parsed.operation)
        if parsed.command == 'cancel':
            return node.cancel()
        return 2
    except (RuntimeError, TimeoutError, ValueError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
