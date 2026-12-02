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

from patrol_robot.keyboard_teleop import command_for_key


class Probe(Node):
    def __init__(self, topic, node_name=None):
        super().__init__(node_name or f"keyboard_teleop_probe_{topic.strip('/').replace('/', '_')}")
        self.messages = []
        self.subscription = self.create_subscription(
            Twist, topic, self.on_message, 10)

    def on_message(self, message):
        self.messages.append((message, time.monotonic()))


def start_pty_process(command, env, startup_delay=2.5):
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


def wait_for_publisher_endpoint(probe, topic, namespace, node_name, timeout=12.0):
    """Wait for the ROS graph to expose the expected publisher endpoint."""
    deadline = time.monotonic() + timeout
    last_endpoints = []
    while time.monotonic() < deadline:
        last_endpoints = probe.get_publishers_info_by_topic(topic)
        if any(endpoint.node_name == node_name
               and endpoint.node_namespace.rstrip("/") == namespace.rstrip("/")
               for endpoint in last_endpoints):
            return
        time.sleep(0.1)
    observed = [
        (endpoint.node_namespace, endpoint.node_name)
        for endpoint in last_endpoints
    ]
    raise AssertionError(
        f"No publisher {namespace}/{node_name} appeared on {topic}; "
        f"observed endpoints: {observed}")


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
            # Use the rclpy graph API rather than the ros2 CLI daemon: the
            # CLI's cached discovery graph can lag behind a newly started PTY.
            wait_for_publisher_endpoint(
                probe2, "/robot_2/cmd_vel", "/robot_1", "teleop")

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
    executor.add_node(probe)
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
            os.write(master_fd, b"w")
            wait_for_message(
                probe,
                lambda msg, _t: math.isclose(msg.linear.x, 0.20, abs_tol=1e-6),
                timeout=5.0)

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
            print("patrol keyboard teleop smoke test passed: W/S/A/D planar mapping and PTY timeout stop.")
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
            probe.destroy_node()
            for process in (odom, server):
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=2)


def main():
    speed = 0.20
    expected = {
        'w': (speed, 0.0),
        's': (-speed, 0.0),
        'a': (0.0, speed),
        'd': (0.0, -speed),
        ' ': (0.0, 0.0),
    }
    for key, (expected_x, expected_y) in expected.items():
        command = command_for_key(key, speed)
        if (not math.isclose(command.linear.x, expected_x, abs_tol=1e-6)
                or not math.isclose(command.linear.y, expected_y, abs_tol=1e-6)
                or abs(command.angular.z) > 1e-6):
            raise AssertionError(f"Incorrect planar keyboard mapping for {key!r}")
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
