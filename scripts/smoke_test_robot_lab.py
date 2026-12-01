#!/usr/bin/env python3
"""Headless checks for the 11/13 key mapping, acceleration ramp and Wander FSM."""
import math
import time

import rclpy
from rclpy.duration import Duration
from sensor_msgs.msg import LaserScan

from robot_lab.keys_to_twist import KEY_MAPPING, ramped_vel
from robot_lab.wander import Wander


def main():
    expected = {
        'w': (0, 1), 'x': (0, -1), 'a': (1, 0),
        'd': (-1, 0), 's': (0, 0),
    }
    assert KEY_MAPPING == expected
    assert math.isclose(ramped_vel(0.0, 1.0, 0.1, 0.4), 0.04)
    assert math.isclose(ramped_vel(0.8, 0.0, 0.1, 0.4), 0.76)
    assert ramped_vel(0.2, 0.1, 0.1, 1.0) == 0.1

    rclpy.init()
    node = Wander()
    try:
        scan = LaserScan()
        scan.angle_min = -math.pi / 2
        scan.angle_increment = math.pi / 180
        scan.range_min = 0.12
        scan.range_max = 3.5
        scan.ranges = [float('inf')] * 181
        scan.ranges[90] = 0.55
        scan.ranges[20] = 0.2  # outside the forward sector
        node.scan_cb(scan)
        assert math.isclose(node.range_ahead, 0.55, abs_tol=1e-6)

        # A fresh scan with no valid front readings must fail safe, not
        # interpret unknown space as an infinitely distant obstacle.
        scan.ranges = [float('nan')] * 181
        node.scan_cb(scan)
        assert math.isnan(node.range_ahead)
        previous_state = node.driving_forward
        node.timer_cb()
        assert node.driving_forward == previous_state

        scan.ranges = [float('inf')] * 181
        scan.ranges[90] = 0.5
        node.scan_cb(scan)
        node.timer_cb()
        assert not node.driving_forward, 'obstacle should trigger spin state'

        node.state_change_time = node.get_clock().now() - Duration(seconds=4.0)
        node.timer_cb()
        assert node.driving_forward, 'spin timeout should return to forward state'

        node.last_scan_time = time.monotonic() - 1.0
        node.timer_cb()
        assert not node.scan_is_fresh(), 'stale LaserScan must be detected'
        print('11/13 robot_lab smoke test passed: keys, ramp, valid scan, unknown scan and FSM.')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
