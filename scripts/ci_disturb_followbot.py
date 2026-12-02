#!/usr/bin/env python3
"""Apply a small pose/yaw disturbance to the live Gazebo Follow-bot and verify continued tracking."""
import math
import sys
import time
from pathlib import Path

import rclpy
from gazebo_msgs.srv import GetEntityState, SetEntityState
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist


class DisturbanceCheck(Node):
    def __init__(self):
        super().__init__('followbot_disturbance_check')
        self.odom = None
        self.commands = []
        self.mask_frames = 0
        self.mask_nonzero = 0
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cmd_cb, 10)
        self.create_subscription(Image, '/followbot/debug/mask', self.mask_cb, qos_profile_sensor_data)

    def odom_cb(self, msg):
        self.odom = msg

    def cmd_cb(self, msg):
        self.commands.append((float(msg.linear.x), float(msg.angular.z)))

    def mask_cb(self, msg):
        self.mask_frames += 1
        if any(msg.data):
            self.mask_nonzero += 1

    def spin_until(self, predicate, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if predicate():
                return
        raise RuntimeError(f'timed out waiting for {description}')

    def wait_future(self, future, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            raise RuntimeError(f'timed out waiting for {description}')
        return future.result()


def main():
    output = Path(sys.argv[1] if len(sys.argv) > 1 else '/tmp/followbot_evidence')
    rclpy.init()
    node = DisturbanceCheck()
    try:
        node.spin_until(lambda: node.odom is not None and node.mask_frames >= 10, 20.0, 'baseline odometry and camera masks')
        # Let the controller follow the native course before perturbing its pose.
        baseline_command_count = len(node.commands)
        time.sleep(12.0)
        rclpy.spin_once(node, timeout_sec=0.1)
        baseline = node.odom
        if baseline is None:
            raise RuntimeError('odometry disappeared before the disturbance')
        service_types = {}
        service_deadline = time.monotonic() + 10.0
        get_name = set_name = None
        while time.monotonic() < service_deadline:
            service_types = dict(node.get_service_names_and_types())
            get_name = next((name for name, types in service_types.items()
                             if name.endswith('/get_entity_state')
                             and 'gazebo_msgs/srv/GetEntityState' in types), None)
            set_name = next((name for name, types in service_types.items()
                             if name.endswith('/set_entity_state')
                             and 'gazebo_msgs/srv/SetEntityState' in types), None)
            if get_name and set_name:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        if not get_name or not set_name:
            raise RuntimeError(
                f'Gazebo state services not found; available services: {sorted(service_types)}')
        get_client = node.create_client(GetEntityState, get_name)
        set_client = node.create_client(SetEntityState, set_name)
        if not get_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'Gazebo get-state service unavailable: {get_name}')
        if not set_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'Gazebo set-state service unavailable: {set_name}')
        get_request = GetEntityState.Request()
        get_request.name = 'waffle'
        get_request.reference_frame = 'world'
        future = get_client.call_async(get_request)
        response = node.wait_future(future, 8.0, 'Gazebo get-entity-state response')
        if response is None or not response.success:
            raise RuntimeError('Gazebo could not query the Waffle pose')
        state = response.state
        # GetEntityState may leave EntityState.name empty; SetEntityState
        # requires the exact Gazebo model name in the request.
        state.name = 'waffle'
        q = state.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        offset = 0.18
        target_yaw = yaw + 0.15
        state.pose.position.x -= math.sin(yaw) * offset
        state.pose.position.y += math.cos(yaw) * offset
        state.pose.orientation.z = math.sin(target_yaw / 2.0)
        state.pose.orientation.w = math.cos(target_yaw / 2.0)
        state.twist = Twist()
        state.reference_frame = 'world'
        set_request = SetEntityState.Request()
        set_request.state = state
        before_mask = node.mask_frames
        before_mask_nonzero = node.mask_nonzero
        before_commands = len(node.commands)
        before_pose = (state.pose.position.x, state.pose.position.y)
        future = set_client.call_async(set_request)
        result = node.wait_future(future, 8.0, 'Gazebo set-entity-state response')
        if result is None or not result.success:
            raise RuntimeError(f'Gazebo rejected pose disturbance: {getattr(result, "status_message", "no response")}')
        post_start = node.odom
        start_index = len(node.commands)
        mask_start = node.mask_frames
        samples = [node.odom]
        deadline = time.monotonic() + 10.0
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.odom is not None:
                samples.append(node.odom)
        if len(samples) < 10:
            raise RuntimeError(f'not enough post-disturbance odometry samples: {len(samples)}')
        path_length = 0.0
        for first, second in zip(samples, samples[1:]):
            p1, p2 = first.pose.pose.position, second.pose.pose.position
            path_length += math.hypot(p2.x - p1.x, p2.y - p1.y)
        post_commands = node.commands[start_index:]
        forward_count = sum(1 for linear, _ in post_commands if abs(linear) > 1e-4)
        turn_count = sum(1 for _, angular in post_commands if abs(angular) > 1e-3)
        post_mask_frames = node.mask_frames - mask_start
        post_mask_nonzero = node.mask_nonzero - before_mask_nonzero
        if post_mask_frames < 10 or post_mask_nonzero < 10:
            raise RuntimeError('camera line mask was lost after the pose/yaw disturbance')
        if forward_count < 10 or turn_count < 1:
            raise RuntimeError('visual controller did not continue forward/steering commands after disturbance')
        if path_length < 0.05:
            raise RuntimeError(f'robot did not resume motion after disturbance: {path_length:.3f} m')
        (output / 'followbot_disturbance.txt').write_text(
            f'get_state_service={get_name}\nset_state_service={set_name}\n'
            f'lateral_offset_m={offset:.2f}\nyaw_offset_rad=0.15\n'
            f'baseline_commands={baseline_command_count}\n'
            f'post_disturbance_mask_frames={post_mask_frames}\n'
            f'post_disturbance_nonzero_mask_frames={post_mask_nonzero}\n'
            f'post_disturbance_forward_commands={forward_count}\n'
            f'post_disturbance_angular_commands={turn_count}\n'
            f'post_disturbance_path_length_m={path_length:.3f}\n'
            f'result=PASS\n',
            encoding='utf-8')
        print(f'Follow-bot disturbance recovery check passed: lateral={offset:.2f} m, yaw=0.15 rad, path={path_length:.3f} m.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
