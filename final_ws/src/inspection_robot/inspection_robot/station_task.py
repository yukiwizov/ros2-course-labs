#!/usr/bin/env python3
"""Independent station inspection service backed by fresh LaserScan data."""

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger


class StationTaskNode(Node):
    def __init__(self):
        super().__init__('inspection_station_task')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('station_topic', '/inspection/current_station')
        self.declare_parameter('station_ack_topic', '/inspection/active_station')
        self.declare_parameter('service_name', '/inspection/perform')
        self.declare_parameter('scan_timeout', 2.0)
        self.declare_parameter('minimum_valid_samples', 10)
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.minimum_valid_samples = int(
            self.get_parameter('minimum_valid_samples').value)
        self._last_scan = None
        self._last_scan_time = None
        self._station = 'unspecified'

        self.create_subscription(
            LaserScan, str(self.get_parameter('scan_topic').value),
            self._scan_callback, qos_profile_sensor_data)
        self.station_ack_pub = self.create_publisher(
            String, str(self.get_parameter('station_ack_topic').value), 10)
        self.create_subscription(
            String, str(self.get_parameter('station_topic').value),
            self._station_callback, 10)
        self.create_service(
            Trigger, str(self.get_parameter('service_name').value),
            self._inspect_callback)
        self.get_logger().info('Station inspection service is ready.')

    def _scan_callback(self, message):
        self._last_scan = message
        self._last_scan_time = time.monotonic()

    def _station_callback(self, message):
        self._station = message.data.strip() or 'unnamed'
        acknowledgement = String()
        acknowledgement.data = self._station
        self.station_ack_pub.publish(acknowledgement)

    def _inspect_callback(self, _request, response):
        if self._last_scan is None or self._last_scan_time is None:
            response.success = False
            response.message = 'Inspection failed: no LaserScan received yet.'
            return response
        age = time.monotonic() - self._last_scan_time
        if age > self.scan_timeout:
            response.success = False
            response.message = (
                f'Inspection failed at {self._station}: LaserScan is stale '
                f'({age:.2f}s old).')
            return response

        ranges = [
            float(value) for value in self._last_scan.ranges
            if math.isfinite(float(value))
            and self._last_scan.range_min <= float(value)
            <= self._last_scan.range_max
        ]
        if len(ranges) < self.minimum_valid_samples:
            response.success = False
            response.message = (
                f'Inspection failed at {self._station}: only {len(ranges)} '
                'valid laser samples.')
            return response

        nearest = min(ranges)
        response.success = True
        response.message = (
            f'Inspection passed at {self._station}: {len(ranges)} valid '
            f'LaserScan samples; nearest obstacle {nearest:.3f} m.')
        self.get_logger().info(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = StationTaskNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
