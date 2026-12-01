#!/usr/bin/env python3
"""Exercise both terminal teleop nodes through pseudo-terminals and ROS topics."""

import math
import os
import pty
import re
import subprocess
import tempfile
import time


def start_pty_process(command, env):
    master_fd, slave_fd = pty.openpty()
    process = subprocess.Popen(
        command, stdin=slave_fd, stdout=slave_fd, stderr=slave_fd,
        env=env, close_fds=True)
    os.close(slave_fd)
    time.sleep(0.8)
    return process, master_fd


def echo_once(topic, env, timeout=6):
    result = subprocess.run(
        ["ros2", "topic", "echo", "--once", topic],
        capture_output=True, text=True, env=env, timeout=timeout)
    if result.returncode != 0:
        raise RuntimeError(
            f"ros2 topic echo failed for {topic} "
            f"(exit={result.returncode}): {result.stderr}")
    return result.stdout


def linear_values(output):
    return [
        float(value)
        for value in re.findall(
            r"linear:\s*\n\s*x:\s*([-+0-9.eE]+)", output)
    ]


def read_pty_output(master_fd):
    os.set_blocking(master_fd, False)
    chunks = []
    while True:
        try:
            chunk = os.read(master_fd, 4096)
            if not chunk:
                break
            chunks.append(chunk)
        except BlockingIOError:
            break
        except OSError:
            break
    return b"".join(chunks).decode(errors="replace")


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


def test_robot_core_cross_namespace():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "44"
    with tempfile.TemporaryFile(mode="w+") as launch_log:
        launch = subprocess.Popen(
            ["ros2", "launch", "robot_bringup", "two_robot.launch.py"],
            stdout=launch_log, stderr=subprocess.STDOUT, env=env)
        teleop = None
        master_fd = None
        try:
            time.sleep(3)
            teleop, master_fd = start_pty_process(
                ["ros2", "run", "robot_core", "teleop", "--ros-args",
                 "-r", "__ns:=/robot_1", "-r", "/robot_1/cmd_vel:=/robot_2/cmd_vel"],
                env)
            node_info = subprocess.run(
                ["ros2", "node", "info", "/robot_1/teleop"],
                capture_output=True, text=True, env=env, timeout=6, check=True)
            if "/robot_2/cmd_vel" not in node_info.stdout:
                raise AssertionError(
                    "teleop publisher was not remapped to /robot_2/cmd_vel:\\n" + node_info.stdout)
            echo = subprocess.Popen(
                ["ros2", "topic", "echo", "--once", "/robot_2/cmd_vel"],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                text=True, env=env)
            time.sleep(0.3)
            for _ in range(4):
                os.write(master_fd, b"w")
                time.sleep(0.1)
            try:
                output, error = echo.communicate(timeout=6)
            except subprocess.TimeoutExpired as exc:
                pty_output = read_pty_output(master_fd)
                raise RuntimeError(
                    "No Twist received on /robot_2/cmd_vel; "
                    f"node info:\\n{node_info.stdout}\\nPTY output:\\n{pty_output}") from exc
            if echo.returncode != 0:
                raise RuntimeError(f"topic echo failed: {error}")
            values = linear_values(output)
            if not any(math.isclose(v, 0.25, abs_tol=1e-6) for v in values):
                raise AssertionError(
                    "robot_core teleop did not publish the W key command to /robot_2/cmd_vel")
            print("robot_core teleop smoke test passed: PTY input and cross-namespace remap.")
        finally:
            stop_process(teleop, master_fd)
            if master_fd is not None:
                os.close(master_fd)
            if launch.poll() is None:
                launch.terminate()
            try:
                launch.wait(timeout=5)
            except subprocess.TimeoutExpired:
                launch.kill()
                launch.wait(timeout=2)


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


def test_patrol_keyboard_teleop():
    env = os.environ.copy()
    env["ROS_DOMAIN_ID"] = "45"
    odom_yaml = (
        "{pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, "
        "orientation: {w: 1.0}}}}"
    )
    server = None
    odom = None
    teleop = None
    master_fd = None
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
            time.sleep(0.1)
            active_output = echo_once("/cmd_vel", env)
            active_values = linear_values(active_output)
            if not any(math.isclose(v, 0.20, abs_tol=1e-6) for v in active_values):
                raise AssertionError(
                    "patrol keyboard teleop did not forward W as forward velocity")

            # The key is sent only once; the node must time out and publish zero.
            time.sleep(0.8)
            stopped_output = echo_once("/cmd_vel", env)
            stopped_values = linear_values(stopped_output)
            if not stopped_values or not math.isclose(
                    stopped_values[-1], 0.0, abs_tol=1e-6):
                raise AssertionError(
                    "patrol keyboard teleop did not stop after key-input timeout")

            print("patrol keyboard teleop smoke test passed: PTY input and key-timeout stop.")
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
            for process in (odom, server):
                if process is not None and process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=2)


def main():
    test_robot_core_cross_namespace()
    test_patrol_keyboard_teleop()


if __name__ == "__main__":
    main()
