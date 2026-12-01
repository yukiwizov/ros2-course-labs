import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


class NavGoals(BasicNavigator):
    """Send a configurable sequence of map-frame waypoints through Nav2."""

    def __init__(self):
        super().__init__(node_name='nav_goals')
        # Each waypoint is (x, y, yaw), flattened for ROS parameter compatibility.
        self.declare_parameter(
            'waypoints',
            [0.5, 0.0, 0.0, 1.0, 0.0, 1.57])
        self.declare_parameter('frame_id', 'map')
        self.frame_id = str(self.get_parameter('frame_id').value)
        raw = list(self.get_parameter('waypoints').value)
        if not raw or len(raw) % 3 != 0:
            raise ValueError('waypoints must contain x, y, yaw triples')
        self.waypoints = [tuple(float(v) for v in raw[i:i + 3])
                          for i in range(0, len(raw), 3)]

    def build_goal(self, x, y, yaw):
        """Create a map-frame PoseStamped goal from planar position and yaw."""
        goal = PoseStamped()
        goal.header.frame_id = self.frame_id
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.position.z = 0.0
        goal.pose.orientation.x = 0.0
        goal.pose.orientation.y = 0.0
        goal.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.orientation.w = math.cos(float(yaw) / 2.0)
        return goal

    def feedback_cb(self, feedback):
        """Report progress while the current NavigateToPose task is running."""
        if feedback is None:
            return
        remaining = getattr(feedback, 'estimated_time_remaining', None)
        recoveries = getattr(feedback, 'number_of_recoveries', None)
        self.get_logger().info(
            f'Navigation feedback: estimated_time_remaining={remaining}, '
            f'recoveries={recoveries}')

    def result_cb(self, result):
        """Report the terminal status for a completed navigation task."""
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('Waypoint reached successfully')
        elif result == TaskResult.CANCELED:
            self.get_logger().warning('Navigation task was canceled')
        else:
            self.get_logger().error('Navigation task failed')

    def run_waypoints(self):
        self.get_logger().info('Waiting for Nav2 to become active...')
        self.waitUntilNav2Active()
        for index, (x, y, yaw) in enumerate(self.waypoints, start=1):
            if not rclpy.ok():
                break
            goal = self.build_goal(x, y, yaw)
            self.get_logger().info(
                f'Sending waypoint {index}/{len(self.waypoints)}: '
                f'x={x:.2f}, y={y:.2f}, yaw={yaw:.2f}')
            self.goToPose(goal)
            while rclpy.ok() and not self.isTaskComplete():
                self.feedback_cb(self.getFeedback())
                rclpy.spin_once(self, timeout_sec=0.2)
            if not rclpy.ok():
                break
            self.result_cb(self.getResult())
            if self.getResult() != TaskResult.SUCCEEDED:
                self.get_logger().error('Stopping waypoint sequence after failure')
                break


def main(args=None):
    rclpy.init(args=args)
    navigator = NavGoals()
    try:
        navigator.run_waypoints()
    except KeyboardInterrupt:
        navigator.cancelTask()
    finally:
        navigator.destroyNode()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
