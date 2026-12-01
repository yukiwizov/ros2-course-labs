import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class ReadingSubscriber(Node):
    def __init__(self):
        super().__init__('reading_subscriber')
        self.declare_parameter('topic', 'reading')
        topic = str(self.get_parameter('topic').value)
        self.subscription = self.create_subscription(
            Float32, topic, self.reading_callback, 10)
        self.get_logger().info(f'Subscribing to {topic}')

    def reading_callback(self, msg):
        self.get_logger().info(f'Received reading: {msg.data:.3f}')


def main(args=None):
    rclpy.init(args=args)
    node = ReadingSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
