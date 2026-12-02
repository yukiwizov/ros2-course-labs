#!/usr/bin/env python3
"""Run the real 10/30 terminal teleop through the dual-robot ROS graph."""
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
from std_msgs.msg import String


class GraphCapture(Node):
    def __init__(self):
        super().__init__('dual_robot_evidence_capture')
        self.commands = {'robot_1': [], 'robot_2': []}
        self.readings = {'robot_1': [], 'robot_2': []}
        for robot in ('robot_1', 'robot_2'):
            self.create_subscription(
                Twist, f'/{robot}/cmd_vel',
                lambda msg, name=robot: self.commands[name].append(
                    (time.monotonic(), float(msg.linear.x), float(msg.angular.z))), 10)
            self.create_subscription(
                String, f'/{robot}/reading',
                lambda msg, name=robot: self.readings[name].append(msg.data), 10)

    def wait_for_both(self, starts, predicate, description, timeout=3.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if all(any(predicate(row[1], row[2]) for row in self.commands[name][starts[name]:])
                   for name in ('robot_1', 'robot_2')):
                return
            time.sleep(0.02)
        detail = {name: self.commands[name][starts[name]:][-5:] for name in starts}
        raise RuntimeError(f'{description} did not reach both robots: {detail}')


def main():
    if len(sys.argv) != 2:
        raise SystemExit('usage: ci_ros_graph_evidence.py OUTPUT_DIR')
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = GraphCapture()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        if all(node.readings[name] for name in ('robot_1', 'robot_2')):
            break
        time.sleep(0.05)
    if not all(node.readings[name] for name in ('robot_1', 'robot_2')):
        raise RuntimeError(f'missing sensor readings: {node.readings}')

    master_fd, slave_fd = pty.openpty()
    env = dict(os.environ)
    env['TERM'] = 'xterm-256color'
    env['PYTHONUNBUFFERED'] = '1'
    proc = subprocess.Popen(
        ['ros2', 'run', 'robot_core', 'teleop'],
        stdin=slave_fd, stdout=slave_fd, stderr=slave_fd, env=env,
        start_new_session=True, close_fds=True)
    os.close(slave_fd)
    transcript = bytearray()

    def capture(name):
        time.sleep(0.25)
        subprocess.run(['import', '-window', 'root', str(out / name)],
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
            if b'Keyboard:' in transcript:
                break
            if proc.poll() is not None:
                raise RuntimeError(f'teleop exited early: {transcript.decode(errors="replace")}')
        else:
            raise RuntimeError('teleop did not become ready on the PTY')
        time.sleep(1.0)

        def press(key, predicate, description, screenshot):
            starts = {name: len(node.commands[name]) for name in node.commands}
            os.write(master_fd, key)
            node.wait_for_both(starts, predicate, description)
            if screenshot:
                capture(screenshot)

        press(b'w', lambda linear, angular: linear > 0.1 and abs(angular) < 0.05,
              'W forward', 'dual_robot_forward.png')
        press(b'a', lambda linear, angular: angular > 0.5,
              'A rotate left', 'dual_robot_rotate_left.png')
        press(b'd', lambda linear, angular: angular < -0.5,
              'D rotate right', 'dual_robot_rotate_right.png')
        press(b' ', lambda linear, angular: abs(linear) < 0.01 and abs(angular) < 0.01,
              'space stop', 'dual_robot_stop.png')
        os.write(master_fd, b'q')
        time.sleep(0.5)

        with (out / 'dual_robot_cmd_vel.csv').open('w', newline='', encoding='utf-8') as handle:
            writer = csv.writer(handle)
            writer.writerow(['robot', 'elapsed_sec', 'linear_x_mps', 'angular_z_rps'])
            all_rows = [row[0] for name in node.commands for row in node.commands[name]]
            origin = min(all_rows) if all_rows else time.monotonic()
            for name in ('robot_1', 'robot_2'):
                writer.writerows((name, t-origin, linear, angular)
                                 for t, linear, angular in node.commands[name])
        (out / 'dual_robot_readings.txt').write_text(
            '\n'.join(f'{name}: {node.readings[name][-1]}' for name in ('robot_1', 'robot_2')) + '\n',
            encoding='utf-8')
        (out / 'dual_robot_metrics.txt').write_text(
            'keys_tested=w,a,d,space\n'
            f"robot_1_cmd_vel_messages={len(node.commands['robot_1'])}\n"
            f"robot_2_cmd_vel_messages={len(node.commands['robot_2'])}\n"
            'fanout_result=PASS\n'
            'sensor_topics_result=PASS\n', encoding='utf-8')
        print('Dual-robot ROS graph passed: one PTY teleop stream reached both namespaced drivers.')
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
