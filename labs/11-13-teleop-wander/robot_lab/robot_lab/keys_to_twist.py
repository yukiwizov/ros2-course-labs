"""Convert key events to smooth Twist velocity commands."""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# Coefficients are (angular.z, linear.x), each in {-1, 0, 1}.
KEY_MAPPING = {
    'w': (0, 1),
    'x': (0, -1),
    'a': (1, 0),
    'd': (-1, 0),
    's': (0, 0),
}


def ramped_vel(v_prev, v_target, dt, accel):
    """Move toward v_target by at most accel * dt in one update."""
    step = max(0.0, float(accel)) * max(0.0, float(dt))
    delta = float(v_target) - float(v_prev)
    if abs(delta) <= step:
        return float(v_target)
    return float(v_prev) + (step if delta > 0.0 else -step)


class KeysToTwist(Node):
    def __init__(self):
        super().__init__('keys_to_twist')
        self.declare_parameter('linear_scale', 0.2)
        self.declare_parameter('angular_scale', 0.6)
        self.declare_parameter('linear_accel', 0.4)
        self.declare_parameter('angular_accel', 1.0)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(String, 'keys', self.keys_cb, 10)
        self.target = Twist()
        self.last = Twist()
        self.last_time = self.get_clock().now()
        self.timer = self.create_timer(0.1, self.timer_cb)
        self.get_logger().info('keys_to_twist ready (10 Hz)')

    def keys_cb(self, msg):
        if not msg.data:
            return
        vels = KEY_MAPPING.get(msg.data[0].lower())
        if vels is None:
            return
        self.target.angular.z = vels[0] * float(
            self.get_parameter('angular_scale').value)
        self.target.linear.x = vels[1] * float(
            self.get_parameter('linear_scale').value)

    def timer_cb(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        if dt <= 0.0:
            return
        out = Twist()
        out.linear.x = ramped_vel(
            self.last.linear.x, self.target.linear.x, dt,
            self.get_parameter('linear_accel').value)
        out.angular.z = ramped_vel(
            self.last.angular.z, self.target.angular.z, dt,
            self.get_parameter('angular_accel').value)
        self.last = out
        self.pub.publish(out)

    def stop(self):
        self.target = Twist()
        self.last = Twist()
        self.pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = KeysToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
