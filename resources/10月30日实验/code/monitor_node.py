"""集中监控节点：汇总多台机器人的传感器读数，统计每条话题的收包情况。

它通过参数 namespaces 决定要监听哪些机器人，并直接拼出「完全限定名」去订阅。
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32


class MonitorNode(Node):
    def __init__(self):
        super().__init__('monitor')

        self.declare_parameter('namespaces', ['robot_1', 'robot_2'])
        self.declare_parameter('report_period', 2.0)

        qos = 10

        self.counts = {}
        self.latest = {}
        for ns in self.get_parameter('namespaces').value:
            topic = f'/{ns}/reading'      # 直接写出完全限定名
            self.counts[ns] = 0
            self.latest[ns] = None
            self.create_subscription(Float32, topic, self._make_cb(ns), qos)
            self.get_logger().info(f'monitor 开始监听 {topic}')

        period = self.get_parameter('report_period').value
        self.create_timer(period, self.on_report)

    def _make_cb(self, ns):
        def cb(msg: Float32):
            self.counts[ns] += 1
            self.latest[ns] = msg.data
        return cb

    def on_report(self):
        for ns, count in self.counts.items():
            value = self.latest[ns]
            shown = 'n/a' if value is None else f'{value:.3f}'
            self.get_logger().info(f'{ns}: 累计 {count} 条, 最新值 {shown}')


def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
