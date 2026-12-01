import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Monitor(Node):
    def __init__(self):
        super().__init__('monitor')
        self.declare_parameter('reading_topic', 'reading')
        topic = str(self.get_parameter('reading_topic').value)
        self.subscription = self.create_subscription(String, topic, self.on_reading, 10)
        self.get_logger().info(f'Monitor listening on {topic}')

    def on_reading(self, msg):
        self.get_logger().info(f'Reading: {msg.data}')


def main(args=None):
    rclpy.init(args=args)
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
