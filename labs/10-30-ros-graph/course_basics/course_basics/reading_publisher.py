import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class ReadingPublisher(Node):
    def __init__(self):
        super().__init__('reading_publisher')
        self.declare_parameter('value', 1.0)
        self.declare_parameter('topic', 'reading')
        self.publisher = self.create_publisher(
            Float32, str(self.get_parameter('topic').value), 10)
        self.value = float(self.get_parameter('value').value)
        self.timer = self.create_timer(0.5, self.publish_reading)
        self.get_logger().info(
            f'Publishing Float32 reading={self.value} on '
            f'{self.get_parameter("topic").value}')

    def publish_reading(self):
        msg = Float32()
        msg.data = self.value
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ReadingPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
