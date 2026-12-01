"""Read individual terminal keystrokes and publish them on the keys topic."""
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class KeyPublisher(Node):
    def __init__(self):
        super().__init__('key_publisher')
        self.pub = self.create_publisher(String, 'keys', 10)
        self.stdin_fd = sys.stdin.fileno()
        self.old_attr = termios.tcgetattr(self.stdin_fd)
        tty.setcbreak(self.stdin_fd)
        self.timer = self.create_timer(0.01, self.poll_key)
        self.get_logger().info('Publishing keystrokes on keys; Ctrl-C to exit')

    def poll_key(self):
        if select.select([self.stdin_fd], [], [], 0)[0]:
            key = sys.stdin.read(1)
            msg = String()
            msg.data = key
            self.pub.publish(msg)

    def restore(self):
        termios.tcsetattr(self.stdin_fd, termios.TCSADRAIN, self.old_attr)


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
