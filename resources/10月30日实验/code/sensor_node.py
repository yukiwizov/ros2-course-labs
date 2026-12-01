"""传感器节点：周期性发布一个传感器读数（话题名：reading）。
"""

import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class SensorNode(Node):
    def __init__(self):
        super().__init__('sensor')

        qos = 10

        self.pub = self.create_publisher(Float32, 'reading', qos)

	# 设置参数，通过命令启动时可进行配置
        self.declare_parameter('period', 0.2)
        period = self.get_parameter('period').value
        self.timer = self.create_timer(period, self.on_timer)
        self.t = 0.0

        self.get_logger().info(
            f'sensor 就绪 | 命名空间={self.get_namespace()} '
            f'| 实际话题={self.resolve_topic_name("reading")}'
        )

    def on_timer(self):
        self.t += self.get_parameter('period').value
        msg = Float32()
        msg.data = 1.0 + 0.5 * math.sin(self.t)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = SensorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
