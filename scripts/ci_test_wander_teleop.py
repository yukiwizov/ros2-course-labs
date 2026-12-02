#!/usr/bin/env python3
"""Exercise the real PTY keyboard publisher and Twist converter in Gazebo."""
import csv
import os
import pty
import select
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class CmdCapture(Node):
    def __init__(self):
        super().__init__('keyboard_teleop_evidence_capture')
        self.commands = []
        self.create_subscription(Twist, '/cmd_vel', self.callback, 10)

    def callback(self, msg):
        self.commands.append((time.monotonic(), float(msg.linear.x), float(msg.angular.z)))

    def wait_for(self, start, predicate, description, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if any(predicate(row[1], row[2]) for row in self.commands[start:]):
                return
            time.sleep(0.02)
        recent = self.commands[start:][-8:]
        raise RuntimeError(f'no /cmd_vel response for {description}; recent={recent}')


def main():
    if len(sys.argv) != 2:
        raise SystemExit('usage: ci_test_wander_teleop.py OUTPUT_DIR')
    output_dir = Path(sys.argv[1])
    output_dir.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = CmdCapture()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    master_fd, slave_fd = pty.openpty()
    env = dict(os.environ)
    env['TERM'] = 'xterm-256color'
    env['PYTHONUNBUFFERED'] = '1'
    proc = subprocess.Popen(
        ['ros2', 'run', 'robot_lab', 'key_publisher'],
        stdin=slave_fd, stdout=slave_fd, stderr=slave_fd, env=env,
        start_new_session=True, close_fds=True)
    os.close(slave_fd)
    transcript = bytearray()
    def capture_screen(name):
        time.sleep(0.3)
        subprocess.run(['import', '-window', 'root', str(output_dir / name)],
                       check=True, timeout=10.0)

    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            ready, _, _ = select.select([master_fd], [], [], 0.1)
            if ready:
                try:
                    transcript.extend(os.read(master_fd, 4096))
                except OSError:
                    break
            if b'Publishing keystrokes' in transcript:
                break
            if proc.poll() is not None:
                raise RuntimeError(f'key_publisher exited early: {transcript.decode(errors="replace")}')
        else:
            raise RuntimeError(f'key_publisher did not become ready: {transcript.decode(errors="replace")}')
        time.sleep(1.0)

        def press(key, predicate, description):
            start = len(node.commands)
            os.write(master_fd, key.encode('ascii'))
            node.wait_for(start, predicate, description)

        press('w', lambda linear, angular: linear > 0.05, 'W forward')
        capture_screen('keyboard_forward.png')
        press('s', lambda linear, angular: abs(linear) < 0.01 and abs(angular) < 0.01, 'S stop after forward')
        press('a', lambda linear, angular: angular > 0.1, 'A rotate left')
        capture_screen('keyboard_rotate_left.png')
        press('s', lambda linear, angular: abs(linear) < 0.01 and abs(angular) < 0.01, 'S stop after left')
        press('d', lambda linear, angular: angular < -0.1, 'D rotate right')
        capture_screen('keyboard_rotate_right.png')
        press('s', lambda linear, angular: abs(linear) < 0.01 and abs(angular) < 0.01, 'S stop after right')
        press('x', lambda linear, angular: linear < -0.05, 'X reverse')
        press('s', lambda linear, angular: abs(linear) < 0.01 and abs(angular) < 0.01, 'S final stop')
        with (output_dir / 'keyboard_teleop_cmd_vel.csv').open('w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(['elapsed_sec', 'linear_x_mps', 'angular_z_rps'])
            origin = node.commands[0][0] if node.commands else time.monotonic()
            writer.writerows((t - origin, linear, angular) for t, linear, angular in node.commands)
        (output_dir / 'keyboard_teleop_metrics.txt').write_text(
            f'cmd_vel_messages={len(node.commands)}\n'
            'keys_tested=w,a,d,x,s\n'
            'result=PASS\n', encoding='utf-8')
        print('Keyboard teleop PTY integration passed: W/A/D/X/S produced expected Twist directions and stops.')
    finally:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=3.0)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            proc.wait(timeout=2.0)
        os.close(master_fd)
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
