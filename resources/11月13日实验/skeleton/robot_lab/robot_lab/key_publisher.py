"""键盘驱动节点：逐字符读键盘，发布到 keys 话题。

本文件骨架已给全，不需要修改。
- termios / tty 把终端设为 cbreak 模式，按键不必等回车
- select(..., 0) 零超时轮询，避免阻塞在 stdin 上
- 100 Hz 定时器轮询，退出时恢复终端属性
"""

import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class KeyPublisher(Node):
    def __init__(self):
        super().__init__('key_publisher')
        self.pub = self.create_publisher(String, 'keys', 10)
        self.old_attr = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        self.timer = self.create_timer(0.01, self.poll_key)
        self.get_logger().info('Publishing keystrokes. Press Ctrl-C to exit...')

    def poll_key(self):
        if select.select([sys.stdin], [], [], 0)[0] == [sys.stdin]:
            msg = String()
            msg.data = sys.stdin.read(1)
            self.pub.publish(msg)

    def restore(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_attr)


def main(args=None):
    rclpy.init(args=args)
    node = KeyPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
