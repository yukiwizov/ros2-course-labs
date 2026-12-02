"""Fan out one ground-station Twist stream to multiple robot namespaces."""

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException


class TeleopFanout(Node):
    """Republish each ground-station command to both robot drivers."""

    def __init__(self):
        super().__init__('teleop_fanout')
        self.declare_parameter(
            'input_topic', '/cmd_vel')
        self.declare_parameter(
            'output_topics', ['/robot_1/cmd_vel', '/robot_2/cmd_vel'])
        input_topic = str(self.get_parameter('input_topic').value)
        output_topics = list(self.get_parameter('output_topics').value)
        if not output_topics:
            raise ValueError('output_topics must contain at least one topic')
        self.output_publishers = [
            self.create_publisher(Twist, str(topic), 10)
            for topic in output_topics
        ]
        self.subscription = self.create_subscription(
            Twist, input_topic, self.command_callback, 10)
        self.get_logger().info(
            f'Forwarding {input_topic} to: {", ".join(map(str, output_topics))}')

    def command_callback(self, msg):
        for publisher in self.output_publishers:
            publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopFanout()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ensure both robot drivers receive a stop command on shutdown.
        if rclpy.ok():
            node.command_callback(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
