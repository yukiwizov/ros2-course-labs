"""Command-line Action client for submitting a patrol waypoint sequence."""

import rclpy
from geometry_msgs.msg import Point
from rclpy.action import ActionClient
from rclpy.node import Node

from patrol_interfaces.action import Patrol


class PatrolGoalClient(Node):
    def __init__(self):
        super().__init__('patrol_goal_client')
        self.declare_parameter('action_name', '/patrol')
        self.declare_parameter(
            'waypoints', [1.0, 0.0, 1.0, 1.0, 0.0, 1.0])
        self.action_client = ActionClient(
            self, Patrol, str(self.get_parameter('action_name').value))
        raw = list(self.get_parameter('waypoints').value)
        if not raw or len(raw) % 2:
            raise ValueError('waypoints must contain x,y pairs')
        self.points = []
        for index in range(0, len(raw), 2):
            point = Point()
            point.x = float(raw[index])
            point.y = float(raw[index + 1])
            point.z = 0.0
            self.points.append(point)

    def feedback_callback(self, message):
        point = message.feedback.point_arrived
        self.get_logger().info(
            f'Reached waypoint {message.feedback.reached_index + 1}: '
            f'x={point.x:.3f}, y={point.y:.3f}')

    def run(self):
        action_name = str(self.get_parameter('action_name').value)
        self.get_logger().info(f'Waiting for Action server {action_name}...')
        while rclpy.ok() and not self.action_client.wait_for_server(
                timeout_sec=1.0):
            self.get_logger().info('Action server not available; waiting...')
        if not rclpy.ok():
            return

        goal = Patrol.Goal()
        goal.points = self.points
        send_future = self.action_client.send_goal_async(
            goal, feedback_callback=self.feedback_callback)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Patrol goal was rejected.')
            return
        self.get_logger().info('Patrol goal accepted; waiting for result.')

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error('Patrol result was not received.')
            return
        result = wrapped.result
        if result.success:
            self.get_logger().info(f'Patrol completed: {result.message}')
        else:
            self.get_logger().error(f'Patrol failed: {result.message}')


def main(args=None):
    rclpy.init(args=args)
    node = PatrolGoalClient()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
