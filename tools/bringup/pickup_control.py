"""Run a guarded Nav2 leg before the existing pick sequence."""

import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_pkg.control_node import ControlNode, OperationCancelled
from control_pkg.task_state import TaskState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class PickupControl(ControlNode):
    """Drive from the waiting waypoint to pickup while the arm is at HOME."""

    def __init__(self):
        self.driving = False
        self.permission = None
        super().__init__()
        self.scan_at = self.joy_neutral_at = self.odom_at = 0.0
        self.stopped_since = None
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        if self.velocity_publisher.topic_name != '/navigation/pickup_stop':
            raise RuntimeError('Pickup stop output must be connected to twist_mux')
        self.waiting = self._waypoint('waiting')
        self.pickup = self._waypoint('pickup')
        self.permission = self.create_publisher(Bool, '/navigation/pickup_locked', 10)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose',
                                      callback_group=self.callback_group)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.tree = str(Path(get_package_share_directory('eated_navigation'))
                        / 'config/short_trial.xml')

    def _waypoint(self, name):
        point = self.declare_parameter(f'{name}_xy_yaw', [math.nan] * 3).value
        if len(point) != 3 or not all(map(math.isfinite, point)):
            raise ValueError(f'Invalid {name} waypoint')
        return point

    def on_scan(self, message):
        if sum(math.isfinite(r) and message.range_min < r <= message.range_max
               for r in message.ranges) >= 10:
            self.scan_at = time.monotonic()

    def on_odom(self, message):
        now = time.monotonic()
        twist = message.twist.twist
        with self._lock:
            if not all(map(math.isfinite, (twist.linear.x, twist.linear.y, twist.angular.z))):
                self.odom_at = 0.0
                self.stopped_since = None
                return
            stopped = (math.hypot(twist.linear.x, twist.linear.y) <= 0.01
                       and abs(twist.angular.z) <= 0.03)
            if not stopped or now - self.odom_at > 0.5:
                self.stopped_since = None
            if stopped and self.stopped_since is None:
                self.stopped_since = now
            self.odom_at = now

    def joy_callback(self, message):
        neutral = (len(message.axes) >= 2 and len(message.buttons) >= 4
                   and all(abs(axis) <= 0.08 for axis in message.axes[:2])
                   and not any(message.buttons))
        self.joy_neutral_at = time.monotonic() if neutral else 0.0
        if self.driving and not neutral:
            self._previous_buttons = list(message.buttons)
            self._handle_emergency_stop('F710')
            return
        super().joy_callback(message)

    def _map_pose(self):
        transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        if not -1.2 <= age <= 0.5:
            raise RuntimeError('Map transform is stale')
        p, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if not all(map(math.isfinite, (p.x, p.y, yaw))):
            raise RuntimeError('Map transform is invalid')
        return p.x, p.y, yaw

    def _check_drive(self):
        if time.monotonic() - min(self.joy_neutral_at, self.scan_at, self.odom_at,
                                  self._joint_received_at) > 0.5:
            raise RuntimeError(
                'Navigation requires fresh joystick, scan, odometry and arm feedback')
        arm_pose = self.home_pose
        if (self._current_joint_positions is None
                or max(abs(a - b) for a, b in zip(self._current_joint_positions, arm_pose))
                > math.radians(4)):
            raise RuntimeError('Arm feedback is outside the HOME drive envelope')
        # Humble applies ROS remaps to graph queries too. Check the raw DDS topic.
        publishers = self.get_publishers_info_by_topic('rt/cmd_vel', no_mangle=True)
        subscribers = self.get_subscriptions_info_by_topic('rt/cmd_vel', no_mangle=True)
        if ([pub.node_name for pub in publishers] != ['twist_mux']
                or not any(sub.node_name == 'diff_drive_controller' for sub in subscribers)):
            raise RuntimeError('Wheel command path must run exclusively through twist_mux')
        return self._map_pose()

    def _base_safety_loop(self):
        with self._lock:
            if self.permission is None:
                return super()._base_safety_loop()
            if self.driving:
                try:
                    self._check_drive()
                except Exception as exc:
                    self._handle_emergency_stop(str(exc))
            self.permission.publish(Bool(data=not self.driving))
            if not self.driving and not self._manual_drive_enabled:
                self._publish_zero_velocity()

    def _lock_navigation(self):
        with self._lock:
            self.driving = False
            if self.permission is not None:
                self.permission.publish(Bool(data=True))
            self._publish_zero_velocity()

    def _handle_emergency_stop(self, source='Y'):
        with self._lock:
            self._lock_navigation()
            super()._handle_emergency_stop(source)

    def _require_pose(self, actual, expected, distance, heading):
        delta = actual[2] - expected[2]
        if (math.dist(actual[:2], expected[:2]) > distance
                or abs(math.atan2(math.sin(delta), math.cos(delta))) > heading):
            raise RuntimeError('Robot pose is outside the waypoint tolerance')

    def _recognition_pick_sequence(self, operation_id):
        if not self._drive_to_waypoint(operation_id, self.waiting, self.pickup):
            return
        try:
            with self._lock:
                self._set_state(TaskState.MOVE_TO_RECOGNITION, operation_id)
        except OperationCancelled:
            return
        super()._recognition_pick_sequence(operation_id)

    def _drive_to_waypoint(self, operation_id, origin, destination):
        """Move with the base mux and require stationary odometry before handing off."""
        try:
            with self._lock:
                self._set_state(TaskState.DRIVE_TO_PICKUP, operation_id)
            self._wait_for_server(self.navigator, 'Nav2', operation_id)
            self._sleep_cancelable(0.4, operation_id)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            x, y, yaw = destination
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation.z = math.sin(yaw / 2)
            goal.pose.pose.orientation.w = math.cos(yaw / 2)
            goal.behavior_tree = self.tree
            with self._lock:
                self._ensure_active(operation_id)
                start = self._check_drive()
                self._require_pose(start, origin, .20, .26)
                if (self.stopped_since is None
                        or time.monotonic() - self.stopped_since < 0.3):
                    raise RuntimeError('Robot must be stationary before navigation')
            handle = self._send_goal(self.navigator, goal, operation_id, 'Nav2 pickup')
            with self._lock:
                self._ensure_active(operation_id)
                self._check_drive()
                self.driving = True
            result = self._wait_result(handle, operation_id, 'Nav2 pickup', timeout=180.0)
            self._lock_navigation()
            if result.status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'Nav2 pickup returned status {result.status}')
            deadline = time.monotonic() + 3.0
            while True:
                self._ensure_active(operation_id)
                with self._lock:
                    if (time.monotonic() - self.odom_at < 0.5
                            and self.stopped_since is not None
                            and time.monotonic() - self.stopped_since >= 0.3):
                        break
                if time.monotonic() >= deadline:
                    raise RuntimeError(
                        'Could not confirm stationary wheels after pickup approach')
                self._sleep_cancelable(0.05, operation_id)
            actual = self._map_pose()
            self._require_pose(actual, destination, .10, .18)
            angle = actual[2] - yaw
            heading_error = math.degrees(math.atan2(math.sin(angle), math.cos(angle)))
            self.get_logger().info(
                f'Nav2 pickup stopped: x={actual[0]:.4f}, y={actual[1]:.4f}, '
                f'yaw={actual[2]:.4f}; error={math.dist(actual[:2], destination[:2]):.4f} m, '
                f'heading_error={heading_error:+.2f} deg')
            return True
        except OperationCancelled:
            return False
        except Exception as exc:
            self._lock_navigation()
            self._fail_operation(operation_id, f'Nav2 pickup failed: {exc}', auto_home=False)
            return False
        finally:
            self._lock_navigation()


def main():
    """Run with independent callbacks for feedback, stop and action results."""
    rclpy.init()
    node = PickupControl()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
