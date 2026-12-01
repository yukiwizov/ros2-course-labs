"""Command-line Service client for switching patrol control modes."""

import rclpy
from rclpy.node import Node

from patrol_interfaces.srv import SwitchMode


class ModeSwitchClient(Node):
    def __init__(self):
        super().__init__('mode_switch_client')
        self.declare_parameter('service_name', '/switch_mode')
        self.declare_parameter('keyboard_control', False)
        self.client = self.create_client(
            SwitchMode, str(self.get_parameter('service_name').value))

    def run(self):
        service_name = str(self.get_parameter('service_name').value)
        keyboard = bool(self.get_parameter('keyboard_control').value)
        while rclpy.ok() and not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f'Waiting for service {service_name}...')
        if not rclpy.ok():
            return

        request = SwitchMode.Request()
        request.keyboard_control = keyboard
        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        response = future.result()
        if response is None:
            self.get_logger().error('Mode switch service returned no response.')
            return
        self.get_logger().info(response.message)


def main(args=None):
    rclpy.init(args=args)
    node = ModeSwitchClient()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
