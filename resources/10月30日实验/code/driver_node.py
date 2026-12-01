"""驱动节点：订阅速度指令（话题名：cmd_vel），并打印当前机器人的速度。"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class DriverNode(Node):
    def __init__(self):
    
        super().__init__('driver')

        self.sub = self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.v = 0.0

        self.get_logger().info(
            f'driver 就绪 | 命名空间={self.get_namespace()} '
            f'| 实际订阅={self.resolve_topic_name("cmd_vel")}'
        )

    def on_cmd(self, msg: Twist):
        self.v = msg.linear.x
        self.get_logger().info(
            f'[{self.get_namespace()}] 速度指令 linear.x={self.v:.2f} '
            f'angular.z={msg.angular.z:.2f}'
        )


def main(args=None):
    rclpy.init(args=args)
    node = DriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
