"""运动生成节点：keys -> Twist，带速度缩放与加速度。

只需要补全两处 TODO，其余框架不要改。
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import Twist

# 键位表：值是 (angular.z 方向系数, linear.x 方向系数)，填写 -1 / 0 / 1。
KEY_MAPPING = {
    'w': (0.0, 1.0),   # 示例：前进
    'x': None,          # TODO(Part 1.1)：后退
    'a': None,          # TODO(Part 1.1)：左转
    'd': None,          # TODO(Part 1.1)：右转
    's': (0.0, 0.0),   # 示例：停止
}


def ramped_vel(v_prev, v_target, dt, accel):
    """朝目标速度逼近，单拍内的变化量不超过 accel * dt。"""
    # TODO(Part 1.2)：

    return v_prev


class KeysToTwist(Node):
    def __init__(self):
        super().__init__('keys_to_twist')
        # 节点参数：可用 --ros-args -p 覆盖，也可以在运行时用 ros2 param set 修改
        self.declare_parameter('linear_scale', 0.2)
        self.declare_parameter('angular_scale', 0.6)
        self.declare_parameter('linear_accel', 0.4)
        self.declare_parameter('angular_accel', 1.0)

        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.sub = self.create_subscription(String, 'keys', self.keys_cb, 10)

        self.target = Twist()
        self.last = Twist()
        self.last_time = self.get_clock().now()

        # 10 Hz 持续发布：/cmd_vel 是「当前速度」的状态流，底盘会保持最后一条指令
        self.timer = self.create_timer(0.1, self.timer_cb)
        self.get_logger().info('keys_to_twist ready (10 Hz)')

    def keys_cb(self, msg):
        if not msg.data:
            return
        vels = KEY_MAPPING.get(msg.data[0])
        if vels is None:
            return  # 未知按键（或还没填的键）直接忽略
        self.target.angular.z = vels[0] * \
            self.get_parameter('angular_scale').value
        self.target.linear.x = vels[1] * \
            self.get_parameter('linear_scale').value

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


def main(args=None):
    rclpy.init(args=args)
    node = KeysToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
