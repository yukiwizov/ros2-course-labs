#!/usr/bin/env python3
"""Exercise both terminal teleop nodes through pseudo-terminals and ROS topics."""

import math
import os
import pty
import subprocess
import tempfile
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class Probe(Node):
    def __init__(self, topic, node_name=None):
        super().__init__(node_name or f"keyboard_teleop_probe_{topic.strip('/').replace('/', '_')}")
        self.messages = []
        self.subscription = self.create_subscription(
            Twist, topic, self.on_message, 10)

    def on_message(self, message):
        self.messages.append((message, time.monotonic()))


def start_pty_process(command, env, startup_delay=1.5):
    master_fd, slave_fd = pty.openpty()
    process = subprocess.Popen(
        command, stdin=slave_fd, stdout=slave_fd, stderr=slave_fd,
        env=env, close_fds=True)
    os.close(slave_fd)
    # Give ROS graph discovery and the node's terminal raw-mode setup time to finish.
    time.sleep(startup_delay)
    if process.poll() is not None:
        os.close(master_fd)
        raise RuntimeError(f"Teleop process exited during startup: {command}")
    return process, master_fd


def stop_process(process, key_fd=None):
    if process is None:
        return
    if process.poll() is None and key_fd is not None:
        try:
            os.write(key_fd, b"q")
        except OSError:
            pass
    if process.poll() is None:
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait(timeout=2)


def wait_for_message(probe, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        for message, timestamp in reversed(probe.messages):
            if predicate(message, timestamp):
                return message, timestamp
        time.sleep(0.02)
    raise AssertionError("No matching Twist message was received before timeout")


def wait_for_service(env, service_name):
    deadline = time.monotonic() + 20.0
    while time.monotonic() < deadline:
        result = subprocess.run(
            ["ros2", "service", "list"], capture_output=True,
            text=True, env=env, timeout=5)
        if service_name in result.stdout.splitlines():
            return
        time.sleep(0.5)
    raise RuntimeError(f"Service {service_name} did not become available")


def test_robot_core_cross_namespace(executor, env):
    with tempfile.TemporaryFile(mode="w+") as launch_log:
        launch = subprocess.Popen(
            ["ros2", "launch", "robot_bringup", "two_robot.launch.py"],
            stdout=launch_log, stderr=subprocess.STDOUT, env=env)
        probe1 = Probe("/robot_1/cmd_vel", "robot_1_teleop_probe")
        probe2 = Probe("/robot_2/cmd_vel", "robot_2_teleop_probe")
        executor.add_node(probe1)
        executor.add_node(probe2)
        teleop = None
        master_fd = None
        try:
            time.sleep(3)

            # Part 4.1: the ground station controls robot 1 only.
            teleop, master_fd = start_pty_process(
                ["ros2", "run", "robot_core", "teleop", "--ros-args",
                 "-r", "cmd_vel:=/robot_1/cmd_vel"], env)
            for _ in range(4):
                os.write(master_fd, b"w")
                time.sleep(0.1)
            wait_for_message(
                probe1,
                lambda msg, _t: math.isclose(msg.linear.x, 0.25, abs_tol=1e-6),
                timeout=5.0)
            time.sleep(0.25)
            if probe2.messages:
                raise AssertionError("Robot 2 received a command during robot-1-only teleop.")
            stop_process(teleop, master_fd)
            os.close(master_fd)
            teleop, master_fd = None, None
            probe1.messages.clear()

            # Cross-namespace remap: a teleop node in robot_1 publishes to robot_2.
            teleop, master_fd = start_pty_process(
                ["ros2", "run", "robot_core", "teleop", "--ros-args",
                 "-r", "__ns:=/robot_1",
                 "-r", "/robot_1/cmd_vel:=/robot_2/cmd_vel"], env)
            node_info = subprocess.run(
                ["ros2", "node", "info", "/robot_1/teleop"],
                capture_output=True, text=True, env=env, timeout=6, check=True)
            if "/robot_2/cmd_vel" not in node_info.stdout:
                raise AssertionError(
                    "teleop publisher was not remapped to /robot_2/cmd_vel:\\n"
                    + node_info.stdout)

            for _ in range(4):
                os.write(master_fd, b"w")
                time.sleep(0.1)
            wait_for_message(
                probe2,
                lambda msg, _t: math.isclose(msg.linear.x, 0.25, abs_tol=1e-6),
                timeout=5.0)
            time.sleep(0.25)
            if probe1.messages:
                raise AssertionError("Robot 1 received a command after remapping to robot 2.")
            print("robot_core teleop smoke test passed: robot-1-only control and cross-namespace remap.")
        finally:
            stop_process(teleop, master_fd)
            if master_fd is not None:
                os.close(master_fd)
            executor.remove_node(probe1)
            executor.remove_node(probe2)
            probe1.destroy_node()
            probe2.destroy_node()
            if launch.poll() is None:
                launch.terminate()
            try:
                launch.wait(timeout=5)
            except subprocess.TimeoutExpired:
                launch.kill()
                launch.wait(timeout=2)


def test_patrol_keyboard_teleop(executor, env):
    odom_yaml = (
        "{pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, "
        "orientation: {w: 1.0}}}}"
    )
    server = None
    odom = None
    teleop = None
    master_fd = None
    probe = Probe("/cmd_vel", "patrol_output_probe")
    teleop_input_probe = Probe("/teleop/cmd_vel", "patrol_teleop_input_probe")
    executor.add_node(probe)
    executor.add_node(teleop_input_probe)
    with tempfile.TemporaryFile(mode="w+") as server_log:
        try:
            server = subprocess.Popen(
                ["ros2", "run", "patrol_robot", "patrol_node"],
                stdout=server_log, stderr=subprocess.STDOUT, env=env)
            odom = subprocess.Popen(
                ["ros2", "topic", "pub", "--rate", "10", "/odom",
                 "nav_msgs/msg/Odometry", odom_yaml],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, env=env)
            wait_for_service(env, "/switch_mode")
            subprocess.run(
                ["ros2", "service", "call", "/switch_mode",
                 "patrol_interfaces/srv/SwitchMode",
                 "{keyboard_control: true}"],
                capture_output=True, text=True, env=env, timeout=8, check=True)

            teleop, master_fd = start_pty_process(
                ["ros2", "run", "patrol_robot", "patrol_keyboard_teleop"], env)
            start_time = time.monotonic()
            os.write(master_fd, b"w")
            wait_for_message(
                probe,
                lambda msg, _t: math.isclose(msg.linear.x, 0.20, abs_tol=1e-6),
                timeout=3.0)

            for _ in range(4):
                os.write(master_fd, b"a")
                time.sleep(0.1)
            wait_for_message(
                teleop_input_probe,
                lambda msg, _t: math.isclose(msg.linear.y, 0.20, abs_tol=1e-6),
                timeout=3.0)
            wait_for_message(
                probe,
                lambda msg, _t: (
                    math.isclose(msg.linear.y, 0.20, abs_tol=1e-6)
                    and abs(msg.angular.z) <= 1e-6
                ),
                timeout=3.0)

            for _ in range(4):
                os.write(master_fd, b"d")
                time.sleep(0.1)
            wait_for_message(
                probe,
                lambda msg, _t: (
                    math.isclose(msg.linear.y, -0.20, abs_tol=1e-6)
                    and abs(msg.angular.z) <= 1e-6
                ),
                timeout=3.0)

            # A single W key event must time out to a zero Twist.
            os.write(master_fd, b"w")
            start_time = time.monotonic()
            wait_for_message(
                probe,
                lambda msg, timestamp: (
                    timestamp >= start_time + 0.7
                    and abs(msg.linear.x) <= 1e-6
                    and abs(msg.linear.y) <= 1e-6
                    and abs(msg.angular.z) <= 1e-6
                ),
                timeout=2.0)
            print("patrol keyboard teleop smoke test passed: planar PTY input and key-timeout stop.")
        finally:
            stop_process(teleop, master_fd)
            if master_fd is not None:
                os.close(master_fd)
            try:
                subprocess.run(
                    ["ros2", "service", "call", "/switch_mode",
                     "patrol_interfaces/srv/SwitchMode",
                     "{keyboard_control: false}"],
                    capture_output=True, text=True, env=env, timeout=5)
            except Exception:
                pass
            executor.remove_node(probe)
            executor.remove_node(teleop_input_probe)
            probe.destroy_node()
            teleop_input_probe.destroy_node()
            for process in (odom, server):
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=2)


def main():
    os.environ["ROS_DOMAIN_ID"] = "44"
    env = os.environ.copy()
    rclpy.init()
    executor = MultiThreadedExecutor(num_threads=2)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        test_robot_core_cross_namespace(executor, env)
        test_patrol_keyboard_teleop(executor, env)
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        rclpy.shutdown()


if __name__ == "__main__":
    main()
