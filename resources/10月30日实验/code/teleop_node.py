"""遥操作节点（地面站）：周期性发布速度指令（话题名：cmd_vel）。

默认运行在根命名空间下。实验要求你在「不修改本文件」的前提下，让它能够指挥指定命名空间里的机器人。
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class TeleopNode(Node):
    def __init__(self):
        super().__init__('teleop')

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)

        self.declare_parameter('period', 0.5)
        self.declare_parameter('speed', 0.6)
        period = self.get_parameter('period').value
        self.t = 0.0
        self.timer = self.create_timer(period, self.on_timer)

        self.get_logger().info(
            f'teleop 就绪 | 命名空间={self.get_namespace()} '
            f'| 实际发布={self.resolve_topic_name("cmd_vel")}'
        )

    def on_timer(self):
        self.t += self.get_parameter('period').value
        msg = Twist()
        msg.linear.x = self.get_parameter('speed').value * math.sin(self.t)
        msg.angular.z = 0.3 * math.cos(self.t)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
