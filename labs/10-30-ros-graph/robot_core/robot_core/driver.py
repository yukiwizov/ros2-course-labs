import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


class Driver(Node):
    """Minimal driver endpoint: receive velocity commands and report them."""

    def __init__(self):
        super().__init__('driver')
        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        topic = str(self.get_parameter('cmd_vel_topic').value)
        self.subscription = self.create_subscription(Twist, topic, self.on_cmd_vel, 10)
        self.get_logger().info(f'Driver listening on {topic}')

    def on_cmd_vel(self, msg):
        self.get_logger().info(
            f'cmd_vel linear.x={msg.linear.x:.2f}, angular.z={msg.angular.z:.2f}')


def main(args=None):
    rclpy.init(args=args)
    node = Driver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
