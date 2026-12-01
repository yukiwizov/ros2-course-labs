"""循环发送巡逻目标点：用 Nav2 的 navigate_to_pose 动作。

共三处 TODO，具体要求见实验要求 Part 3。
"""

import math

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


# 巡逻点 (x, y, yaw)：map 帧坐标（米）+ 到达时车头的朝向（弧度）。
# 点数和数值自由指定；yaw=0 朝 +x，正值逆时针。
WAYPOINTS = [
    (0.0, 0.0, 0.0),
    (1.0, 0.0, 1.57),
    (1.0, 1.0, 3.14),
]


def yaw_to_quaternion(yaw):
    """把偏航角（弧度）转成四元数 (x, y, z, w)。"""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class NavGoals(Node):
    def __init__(self):
        super().__init__('nav_goals')
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.index = 0

    def start(self):
        self.get_logger().info('等待 navigate_to_pose 动作服务端...')
        self.client.wait_for_server()
        self.get_logger().info('动作服务端已就绪')
        self.send_current_waypoint()

    def send_current_waypoint(self):
        x, y, yaw = WAYPOINTS[self.index]
        self.get_logger().info(
            f'发送第 {self.index + 1}/{len(WAYPOINTS)} 个目标: '
            f'({x}, {y}), yaw={yaw}')
        goal = self.build_goal(x, y, yaw)
        future = self.client.send_goal_async(
            goal, feedback_callback=self.feedback_cb)
        future.add_done_callback(self.goal_response_cb)

    def build_goal(self, x, y, yaw):
        goal = NavigateToPose.Goal()
        # TODO(Part 3.1)：由 (x, y, yaw) 构造并返回目标消息

        return goal

    def feedback_cb(self, msg):
        # TODO(Part 3.2)：打印导航进度

        pass

    def goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('目标被拒绝')
            return
        self.get_logger().info('目标已接受')
        goal_handle.get_result_async().add_done_callback(self.result_cb)

    def result_cb(self, future):
        # TODO(Part 3.3)：判断结果并推进到下一个巡逻点

        pass


def main(args=None):
    rclpy.init(args=args)
    node = NavGoals()
    node.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
