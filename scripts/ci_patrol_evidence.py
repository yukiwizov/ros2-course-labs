#!/usr/bin/env python3
"""Exercise patrol action pause/resume and real PTY keyboard teleoperation."""
import math
import os
import pty
import select
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node

from patrol_interfaces.action import Patrol
from patrol_interfaces.srv import SwitchMode


class PatrolEvidence(Node):
    def __init__(self):
        super().__init__('ci_patrol_evidence')
        self.action_client = ActionClient(self, Patrol, '/patrol')
        self.mode_client = self.create_client(SwitchMode, '/switch_mode')
        self.positions = []
        self.feedback = []
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)

    def on_odom(self, msg):
        self.positions.append((time.monotonic(),
                               float(msg.pose.pose.position.x),
                               float(msg.pose.pose.position.y)))

    def on_feedback(self, wrapped):
        feedback = wrapped.feedback
        self.feedback.append((int(feedback.reached_index),
                              float(feedback.point_arrived.x),
                              float(feedback.point_arrived.y),
                              str(feedback.status)))
        print(f'Patrol feedback: {feedback.status}', flush=True)

    def spin_until(self, future, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not future.done():
            raise TimeoutError(f'timed out waiting for {description}')
        return future.result()

    def switch_mode(self, keyboard):
        request = SwitchMode.Request()
        request.keyboard_control = bool(keyboard)
        response = self.spin_until(self.mode_client.call_async(request), 5.0, 'mode switch')
        if response is None:
            raise RuntimeError('mode switch returned no response')
        print(response.message, flush=True)
        return response.message

    def pump_for(self, duration):
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_feedback_index(self, index, timeout=20.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if any(item[0] == index for item in self.feedback):
                return
            rclpy.spin_once(self, timeout_sec=0.05)
        raise TimeoutError(f'patrol waypoint {index} was not reached')


def main():
    out = Path('/tmp/patrol_evidence')
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = PatrolEvidence()
    master_fd = slave_fd = None
    teleop = None
    try:
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and len(node.positions) < 5:
            rclpy.spin_once(node, timeout_sec=0.05)
        if len(node.positions) < 5:
            raise RuntimeError('point-robot simulator did not publish fresh odometry')
        if not node.action_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('patrol action server unavailable')
        if not node.mode_client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('switch_mode service unavailable')
        goal = Patrol.Goal()
        first = Point(); first.x = 0.35; first.y = 0.0; first.z = 0.0
        second = Point(); second.x = 0.35; second.y = 1.0; second.z = 0.0
        goal.points = [first, second]
        goal_future = node.action_client.send_goal_async(goal, feedback_callback=node.on_feedback)
        goal_handle = node.spin_until(goal_future, 10.0, 'patrol goal acceptance')
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError('patrol action goal was rejected')
        result_future = goal_handle.get_result_async()
        node.wait_feedback_index(0, timeout=20.0)

        node.switch_mode(True)
        master_fd, slave_fd = pty.openpty()
        env = dict(os.environ); env['TERM'] = 'xterm-256color'; env['PYTHONUNBUFFERED'] = '1'
        teleop = subprocess.Popen(
            ['ros2', 'run', 'patrol_robot', 'patrol_keyboard_teleop'],
            stdin=slave_fd, stdout=slave_fd, stderr=slave_fd, env=env,
            start_new_session=True, close_fds=True)
        os.close(slave_fd); slave_fd = None
        transcript = bytearray()
        ready_deadline = time.monotonic() + 8.0
        while time.monotonic() < ready_deadline:
            ready, _, _ = select.select([master_fd], [], [], 0.1)
            if ready:
                try: transcript.extend(os.read(master_fd, 4096))
                except OSError: break
            if b'W/S forward/back' in transcript:
                break
            if teleop.poll() is not None:
                raise RuntimeError(f'patrol keyboard teleop exited early: {transcript.decode(errors="replace")}')
        else:
            raise RuntimeError('patrol keyboard teleop did not become ready')
        node.pump_for(0.5)
        position_before = node.positions[-1][1:]
        os.write(master_fd, b'w')
        node.pump_for(0.45)
        os.write(master_fd, b'a')
        node.pump_for(0.45)
        os.write(master_fd, b' ')
        node.pump_for(0.4)
        position_after = node.positions[-1][1:]
        manual_delta = math.hypot(position_after[0] - position_before[0],
                                  position_after[1] - position_before[1])
        if manual_delta < 0.04:
            raise RuntimeError(f'keyboard mode did not move the point robot: delta={manual_delta:.3f}')
        if result_future.done():
            raise RuntimeError('patrol action should remain active while keyboard mode pauses waypoint progress')
        time.sleep(0.3)
        subprocess.run(['import', '-window', 'root', str(out / 'patrol_manual_control.png')],
                       check=True, timeout=10.0)
        node.switch_mode(False)
        if teleop.poll() is None:
            os.write(master_fd, b'q')
            try: teleop.wait(timeout=3.0)
            except subprocess.TimeoutExpired: os.killpg(teleop.pid, signal.SIGINT); teleop.wait(timeout=3.0)
        if not result_future.done():
            node.spin_until(result_future, 30.0, 'patrol action completion')
        wrapped = result_future.result()
        result = wrapped.result
        if not result.success:
            raise RuntimeError(f'patrol action failed: {result.message}')
        subprocess.run(['import', '-window', 'root', str(out / 'patrol_auto_resume.png')],
                       check=True, timeout=10.0)
        with (out / 'patrol_feedback.txt').open('w', encoding='utf-8') as handle:
            for item in node.feedback:
                handle.write(f'waypoint={item[0]} x={item[1]:.3f} y={item[2]:.3f} status={item[3]}\n')
        (out / 'patrol_metrics.txt').write_text(
            'goal_accepted=True\n'
            'first_waypoint_reached=True\n'
            'keyboard_mode_service=True\n'
            f'manual_displacement_m={manual_delta:.3f}\n'
            'action_remained_active_during_keyboard=True\n'
            'automatic_mode_resumed=True\n'
            'patrol_result=SUCCEEDED\n'
            f'feedback_count={len(node.feedback)}\n', encoding='utf-8')
        print('Patrol action pause/resume, SwitchMode service and PTY keyboard control passed.')
    finally:
        if teleop is not None and teleop.poll() is None:
            try: os.killpg(teleop.pid, signal.SIGINT); teleop.wait(timeout=2.0)
            except Exception: teleop.kill()
        if master_fd is not None: os.close(master_fd)
        if slave_fd is not None: os.close(slave_fd)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
