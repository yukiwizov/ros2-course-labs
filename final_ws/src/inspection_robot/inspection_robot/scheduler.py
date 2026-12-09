#!/usr/bin/env python3
"""Nav2-backed inspection task scheduler with cancellation and recovery."""

import copy
import math
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from inspection_interfaces.action import Inspection
from inspection_interfaces.srv import DockStation, RobotStatus


class TaskCanceled(Exception):
    """Raised when the external inspection action is canceled."""


class InspectionScheduler(Node):
    STATES = ('IDLE', 'NAVIGATING', 'DOCKING', 'INSPECTING', 'RECOVERING', 'RETURNING')

    def __init__(self):
        super().__init__('inspection_scheduler')
        self.declare_parameter('navigate_action', '/navigate_to_pose')
        self.declare_parameter('inspection_action', '/inspection')
        self.declare_parameter('status_service', '/inspection/status')
        self.declare_parameter('station_service', '/inspection/perform')
        self.declare_parameter('docking_service', '/inspection/dock')
        self.declare_parameter('docking_cancel_topic', '/inspection/docking/cancel')
        self.declare_parameter('station_topic', '/inspection/current_station')
        self.declare_parameter('station_ack_topic', '/inspection/active_station')
        self.declare_parameter('amcl_pose_topic', '/amcl_pose')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('navigation_timeout', 180.0)
        self.declare_parameter('station_timeout', 8.0)
        self.declare_parameter('recovery_attempts', 1)

        self._lock = threading.RLock()
        self._active = False
        self._enabled = True
        self._state = 'IDLE'
        self._initial_pose = None
        self._expected_station = None
        self._station_ack_event = threading.Event()
        self._callback_group = ReentrantCallbackGroup()
        self._nav_group = ReentrantCallbackGroup()

        self.station_pub = self.create_publisher(
            String, str(self.get_parameter('station_topic').value), 10)
        amcl_pose_qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter('amcl_pose_topic').value),
            self._amcl_callback, amcl_pose_qos,
            callback_group=self._callback_group)
        self.create_subscription(
            String, str(self.get_parameter('station_ack_topic').value),
            self._station_ack_callback,
            10, callback_group=self._callback_group)
        self.nav_client = ActionClient(
            self, NavigateToPose,
            str(self.get_parameter('navigate_action').value),
            callback_group=self._nav_group)
        self.station_client = self.create_client(
            Trigger, str(self.get_parameter('station_service').value),
            callback_group=self._callback_group)
        self.docking_client = self.create_client(
            DockStation, str(self.get_parameter('docking_service').value),
            callback_group=self._callback_group)
        self.docking_cancel_pub = self.create_publisher(
            String, str(self.get_parameter('docking_cancel_topic').value), 10)
        self.status_server = self.create_service(
            RobotStatus, str(self.get_parameter('status_service').value),
            self._status_callback, callback_group=self._callback_group)
        self.action_server = ActionServer(
            self, Inspection,
            str(self.get_parameter('inspection_action').value),
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._callback_group)
        self.get_logger().info(
            'Inspection scheduler ready; waiting for AMCL pose and Nav2.')

    def _amcl_callback(self, message):
        pose = PoseStamped()
        pose.header = copy.deepcopy(message.header)
        pose.header.stamp = self.get_clock().now().to_msg()
        if not pose.header.frame_id:
            pose.header.frame_id = str(self.get_parameter('frame_id').value)
        pose.pose = copy.deepcopy(message.pose.pose)
        with self._lock:
            self._initial_pose = pose

    def _station_ack_callback(self, message):
        with self._lock:
            if message.data == self._expected_station:
                self._station_ack_event.set()

    def _transition(self, state, detail):
        with self._lock:
            previous = self._state
            self._state = state
        self.get_logger().info(
            f'[STATE] {previous} -> {state} | {detail}')

    def _snapshot(self):
        with self._lock:
            return self._state, self._enabled, self._active

    def _status_callback(self, request, response):
        command = request.command.strip().lower()
        with self._lock:
            previous_state = self._state
            if command == 'enable':
                self._enabled = True
                if not self._active:
                    self._state = 'IDLE'
                response.success = True
                response.message = 'Inspection scheduler enabled.'
            elif command == 'disable':
                if self._active:
                    response.success = False
                    response.message = (
                        'Cannot disable while an inspection task is active.')
                else:
                    self._enabled = False
                    self._state = 'DISABLED'
                    response.success = True
                    response.message = 'Inspection scheduler disabled.'
            elif command == 'query':
                response.success = True
                response.message = 'Status query completed.'
            else:
                response.success = False
                response.message = (
                    'Unsupported command. Use query, enable, or disable.')
            response.state = self._state
            response.accepting_tasks = (
                self._enabled and not self._active
                and self._initial_pose is not None)
        if previous_state != response.state:
            self.get_logger().info(
                f'[STATE] {previous_state} -> {response.state} | '
                f'status command={command}')
        self.get_logger().info(
            f'[STATUS] command={command} state={response.state} '
            f'accepting_tasks={response.accepting_tasks}')
        return response

    def _goal_callback(self, request):
        count = len(request.station_poses)
        if (count < 3 or len(request.station_names) != count
                or len(set(request.station_names)) != count
                or any(not name.strip() for name in request.station_names)):
            self.get_logger().warning(
                'Rejected goal: at least three stations with matching names '
                'and poses are required.')
            return GoalResponse.REJECT
        with self._lock:
            if not self._enabled or self._active or self._initial_pose is None:
                reason = (
                    'disabled' if not self._enabled else
                    'another task is active' if self._active else
                    'initial AMCL pose is unavailable')
                self.get_logger().warning(f'Rejected inspection goal: {reason}.')
                return GoalResponse.REJECT
            self._active = True
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        self.get_logger().warning('Inspection cancellation requested.')
        return CancelResponse.ACCEPT

    @staticmethod
    def _wait_future(future, timeout, goal_handle=None):
        """Wait without recursively spinning the node's executor."""
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        deadline = time.monotonic() + timeout
        while not event.wait(0.1):
            if goal_handle is not None and goal_handle.is_cancel_requested:
                return None
            if time.monotonic() >= deadline:
                return None
        return future.result()

    def _navigate(self, pose, goal_handle):
        timeout = float(self.get_parameter('navigation_timeout').value)
        wait_deadline = time.monotonic() + 10.0
        while not self.nav_client.wait_for_server(timeout_sec=0.5):
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()
            if time.monotonic() >= wait_deadline:
                self.get_logger().error('Nav2 navigate_to_pose server unavailable.')
                return False

        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = copy.deepcopy(pose)
        send_future = self.nav_client.send_goal_async(nav_goal)
        # Resolve the goal response before honoring cancellation so an accepted
        # Nav2 goal can always be canceled explicitly.
        nav_handle = self._wait_future(send_future, 10.0)
        if nav_handle is None:
            self.get_logger().error('Timed out waiting for Nav2 goal response.')
            return False
        if not nav_handle.accepted:
            self.get_logger().warning('Nav2 rejected a station navigation goal.')
            return False
        result_future = nav_handle.get_result_async()
        if goal_handle.is_cancel_requested:
            self._wait_future(nav_handle.cancel_goal_async(), 5.0)
            self._wait_future(result_future, 5.0)
            raise TaskCanceled()

        deadline = time.monotonic() + timeout
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                cancel_future = nav_handle.cancel_goal_async()
                self._wait_future(cancel_future, 5.0)
                # Do not release the scheduler until Nav2 reports a terminal
                # result for the canceled goal.
                self._wait_future(result_future, 5.0)
                raise TaskCanceled()
            if time.monotonic() >= deadline:
                cancel_future = nav_handle.cancel_goal_async()
                self._wait_future(cancel_future, 5.0)
                self._wait_future(result_future, 5.0)
                self.get_logger().error('Nav2 navigation timed out; goal canceled.')
                return False
            time.sleep(0.05)
        wrapped = result_future.result()
        return wrapped is not None and wrapped.status == GoalStatus.STATUS_SUCCEEDED

    def _dock(self, station_name, target_yaw, goal_handle):
        deadline = time.monotonic() + 10.0
        while not self.docking_client.wait_for_service(timeout_sec=0.25):
            if goal_handle.is_cancel_requested:
                self.docking_cancel_pub.publish(String(data='cancel'))
                raise TaskCanceled()
            if time.monotonic() >= deadline:
                return False, 'Visual docking service is not ready.'
        request = DockStation.Request()
        request.station_name = station_name
        request.target_yaw = float(target_yaw)
        future = self.docking_client.call_async(request)
        response = self._wait_future(future, 35.0, goal_handle)
        if response is None:
            self.docking_cancel_pub.publish(String(data='cancel'))
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()
            return False, 'Visual docking service timed out.'
        detail = (
            f'{response.message} lateral={response.lateral_error:.4f}, '
            f'area_error={response.area_error:.4f}, '
            f'angle={response.angle_error_deg:.2f} deg, '
            f'iterations={response.iterations}.')
        return bool(response.success), detail

    def _inspect(self, station_name, goal_handle):
        timeout = float(self.get_parameter('station_timeout').value)
        deadline = time.monotonic() + 8.0
        while not self.station_client.wait_for_service(timeout_sec=0.25):
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()
            if time.monotonic() >= deadline:
                return False, 'Station inspection service is not ready.'
        with self._lock:
            self._expected_station = station_name
            self._station_ack_event.clear()
        station = String()
        station.data = station_name
        self.station_pub.publish(station)
        acknowledgement_deadline = time.monotonic() + 3.0
        while not self._station_ack_event.wait(0.1):
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()
            if time.monotonic() >= acknowledgement_deadline:
                return False, 'Station task node did not acknowledge the selected station.'
        future = self.station_client.call_async(Trigger.Request())
        response = self._wait_future(future, timeout, goal_handle)
        if response is None:
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()
            return False, 'Station inspection service timed out.'
        return bool(response.success), str(response.message)

    def _publish_feedback(self, goal_handle, state, completed, total,
                          station, detail):
        feedback = Inspection.Feedback()
        feedback.state = state
        feedback.completed_stations = completed
        feedback.total_stations = total
        feedback.current_station = station
        feedback.detail = detail
        goal_handle.publish_feedback(feedback)

    @staticmethod
    def _yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _execute_callback(self, goal_handle):
        request = goal_handle.request
        names = list(request.station_names)
        poses = list(request.station_poses)
        total = len(poses)
        results = []
        failures = []
        with self._lock:
            return_pose = copy.deepcopy(self._initial_pose)

        try:
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()

            for index, (name, pose) in enumerate(zip(names, poses)):
                if goal_handle.is_cancel_requested:
                    raise TaskCanceled()

                self._transition('NAVIGATING', f'Going to station {name}.')
                self._publish_feedback(
                    goal_handle, 'NAVIGATING', index, total, name,
                    f'Navigating to {name}.')
                reached = self._navigate(pose, goal_handle)
                if not reached:
                    self._transition('RECOVERING', f'Navigation failed at {name}.')
                    recovered = False
                    attempts = int(self.get_parameter('recovery_attempts').value)
                    for attempt in range(max(0, attempts)):
                        if goal_handle.is_cancel_requested:
                            raise TaskCanceled()
                        self.get_logger().warning(
                            f'Retrying station {name}, attempt {attempt + 1}.')
                        if self._navigate(pose, goal_handle):
                            recovered = True
                            break
                    if not recovered:
                        message = f'{name}: skipped after navigation failure.'
                        failures.append(message)
                        results.append(message)
                        self._publish_feedback(
                            goal_handle, 'RECOVERING', index + 1, total, name,
                            message)
                        continue

                # Nav2 has stopped at the pre-docking pose. Only the visual
                # servo now owns /cmd_vel; inspection is gated on stable alignment.
                self._transition('DOCKING', f'Aligning with yellow marker at {name}.')
                self._publish_feedback(
                    goal_handle, 'DOCKING', index, total, name,
                    f'Visual alignment with yellow station marker at {name}.')
                target_yaw = self._yaw_from_quaternion(pose.pose.orientation)
                docked, dock_message = self._dock(name, target_yaw, goal_handle)
                if not docked:
                    self._transition('RECOVERING', f'Docking failed at {name}.')
                    attempts = int(self.get_parameter('recovery_attempts').value)
                    for attempt in range(max(0, attempts)):
                        if goal_handle.is_cancel_requested:
                            raise TaskCanceled()
                        self.get_logger().warning(
                            f'Retrying visual docking at {name}, attempt {attempt + 1}.')
                        docked, dock_message = self._dock(name, target_yaw, goal_handle)
                        if docked:
                            self._transition(
                                'DOCKING', f'Visual docking recovered at {name}.')
                            break
                    if not docked:
                        message = f'{name}: inspection skipped because docking failed. {dock_message}'
                        failures.append(message)
                        results.append(message)
                        self._publish_feedback(
                            goal_handle, 'RECOVERING', index + 1, total, name,
                            message)
                        continue

                self._transition('INSPECTING', f'Checking station {name}.')
                self._publish_feedback(
                    goal_handle, 'INSPECTING', index, total, name,
                    f'Running station inspection at {name}.')
                ok, message = self._inspect(name, goal_handle)
                if not ok:
                    self._transition('RECOVERING', f'Inspection failed at {name}.')
                    attempts = int(self.get_parameter('recovery_attempts').value)
                    for attempt in range(max(0, attempts)):
                        if goal_handle.is_cancel_requested:
                            raise TaskCanceled()
                        self.get_logger().warning(
                            f'Retrying inspection at {name}, attempt {attempt + 1}.')
                        ok, message = self._inspect(name, goal_handle)
                        if ok:
                            self._transition(
                                'INSPECTING',
                                f'Inspection recovered at station {name}.')
                            break
                results.append(f'{name}: {message}')
                if not ok:
                    failures.append(f'{name}: inspection failed.')
                self._publish_feedback(
                    goal_handle, 'INSPECTING' if ok else 'RECOVERING',
                    index + 1, total, name, message)

            if goal_handle.is_cancel_requested:
                raise TaskCanceled()

            self._transition('RETURNING', 'Returning to the initial AMCL pose.')
            self._publish_feedback(
                goal_handle, 'RETURNING', total, total, 'START',
                'Returning to the initial robot pose.')
            if not self._navigate(return_pose, goal_handle):
                failures.append('Return-to-start navigation failed.')
                results.append('START: return navigation failed.')
            if goal_handle.is_cancel_requested:
                raise TaskCanceled()

            result = Inspection.Result()
            result.station_results = results
            result.success = not failures
            result.summary = (
                f'Completed {total} station(s); {len(failures)} issue(s). '
                + ('All checks passed.' if not failures
                   else 'See station_results for skipped or failed steps.'))
            if failures:
                goal_handle.abort()
            else:
                goal_handle.succeed()
            return result

        except TaskCanceled:
            result = Inspection.Result()
            result.success = False
            result.summary = 'Inspection task canceled; active Nav2 goal stopped.'
            result.station_results = results
            goal_handle.canceled()
            return result
        except Exception as exc:
            self.get_logger().exception(f'Unhandled inspection error: {exc}')
            result = Inspection.Result()
            result.success = False
            result.summary = f'Inspection task aborted: {exc}'
            result.station_results = results
            goal_handle.abort()
            return result
        finally:
            with self._lock:
                self._active = False
                final_state = 'IDLE' if self._enabled else 'DISABLED'
                previous_state = self._state
                self._state = final_state
                accepting = self._enabled
            self.get_logger().info(
                f'[STATE] {previous_state} -> {final_state} | task finished; '
                f'accepting_tasks={accepting}')


def main(args=None):
    rclpy.init(args=args)
    node = InspectionScheduler()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
