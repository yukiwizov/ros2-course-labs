import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Sensor(Node):
    """Publish a configurable simulated sensor reading as std_msgs/String."""

    def __init__(self):
        super().__init__('sensor')
        self.declare_parameter('reading', 'sensor online')
        self.declare_parameter('reading_topic', 'reading')
        self.declare_parameter('publish_period', 1.0)
        self.reading = str(self.get_parameter('reading').value)
        topic = str(self.get_parameter('reading_topic').value)
        period = float(self.get_parameter('publish_period').value)
        if period <= 0.0:
            raise ValueError('publish_period must be greater than zero')
        self.publisher = self.create_publisher(String, topic, 10)
        self.timer = self.create_timer(period, self.publish_reading)
        self.get_logger().info(f'Publishing String readings on {topic}')

    def publish_reading(self):
        msg = String()
        msg.data = self.reading
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = Sensor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
