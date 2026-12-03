"""Run guarded Nav2 legs around the existing pick and release sequence."""

import json
import math
import subprocess
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from threading import Thread
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from control_pkg.control_node import ActionOutcomeUnknown, ControlNode, OperationCancelled
from control_pkg.task_state import TaskState
from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped, Twist
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from nav2_msgs.action import BackUp, ComputePathToPose, DriveOnHeading, NavigateToPose, Spin
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import SetInitialPose
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from std_srvs.srv import Empty, Trigger
from tf2_ros import TransformException

from departure_heading import departure_heading
from eated_auto import run_pose_estimator
from pickup_localization import (
    StagingUnavailable, b_centerline_actions, b_parking_step, b_repeat_correction,
    clear_forward_footprint, confirmed_scan_pose, move_footprint, near_b_reference, scan_pose_request, straight_progress,
)


DEPTH_RECOVERY_SEC = 2.0
# At 0.045 m/s, 0.75 s grid age + 0.5 s odometry age + 0.15 s control latency
# and braking at 0.06 m/s² require about 0.080 m. Re-evaluate from current odometry.
FORWARD_LOOKAHEAD_M = .10


class FeedbackPending(RuntimeError):
    """Fresh navigation feedback is required before unlocking the wheels."""


class ParkingDepthStale(RuntimeError):
    """Usable depth obstacle returns have not arrived recently enough."""


class ParkingReplan(Exception):
    """A parking leg needs a new path or fresh feedback before another goal."""


class CenterlineCorrectionUnavailable(RuntimeError):
    """The current scan would require another disallowed reverse correction."""


class PickupControl(ControlNode):
    """Drive to pickup at HOME and optionally drive to delivery at CARGO."""

    voice_roundtrip = False
    supervised_a_roundtrip = False
    stop_after_backup = False
    _transit_handle = None
    _transit_pause = None
    _awaiting_transit = False
    _turn_in_progress = False
    _turn_pause = None
    _straight_leg = None

    def __init__(self):
        self.driving = False
        self._parking_goal = None
        self._depth_pause_at = None
        self.alignment_origin = None
        self.aligned_pickup = None
        self.permission = None
        super().__init__()
        self.marker_audit = self.declare_parameter('marker_view_audit', False).value
        self.stop_after_backup = self.declare_parameter('stop_after_backup', False).value
        self.voice_roundtrip = self.declare_parameter('voice_roundtrip', False).value
        self.supervised_a_roundtrip = self.declare_parameter('supervised_a_roundtrip', False).value
        self.mapping_only = self.declare_parameter('mapping_only', False).value
        self.navigation_check_b = self.declare_parameter('navigation_check_b', False).value
        self.marker_parking_trial = self.declare_parameter('marker_parking_trial', 0).value
        self.b_view_comparison = self.declare_parameter('b_view_comparison', False).value
        self.marker_pick_site = self.declare_parameter('marker_pick_site', 'b').value
        self.scan_turn_pub = None
        self.turn_scan = None
        if self.declare_parameter('scan_guarded_turn', False).value:
            if self.marker_pick_site != 'a':
                raise ValueError('Scan-guided rotation requires pickup A')
            self.scan_turn_pub = self.create_publisher(Twist, '/navigation/marker_turn', 1)
        self.b_marker_pick = self.declare_parameter('b_marker_pick', False).value
        self.assume_observation = self.declare_parameter('assume_observation', False).value
        self.resume_a_final = self.declare_parameter('resume_a_final', False).value
        self.view_stage_start = None
        if self.b_view_comparison:
            values = self.declare_parameter('view_stage_start', [0., 0., 0.]).value
            if any(values):
                self.view_stage_start = tuple(values)
        self.auto_pickup_b = self.declare_parameter('auto_pickup_b', False).value
        self.precision_b = self.navigation_check_b or self.auto_pickup_b
        self.start_at_observation = self.declare_parameter('start_at_observation', False).value
        self.resume_b_parking = self.declare_parameter('resume_b_parking', False).value
        if self.resume_b_parking:
            self.parking_start = self._waypoint('parking_start')
        self.dock_depth = None
        if self.precision_b:
            from dock_depth import DockDepth
            self.parking_grid = self.parking_polygon = None
            for msg, topic, field in (
                    (Costmap, 'costmap_raw', 'parking_grid'),
                    (PolygonStamped, 'published_footprint', 'parking_polygon')):
                self.create_subscription(msg, '/local_costmap/' + topic,
                                         lambda m, key=field: setattr(self, key, m),
                                         qos_profile_sensor_data)
            # Keep image callbacks independent of Nav2 action and TF callbacks.
            if not self.b_view_comparison:
                self.dock_depth = DockDepth(rclpy.create_node(
                    'pickup_dock_depth', use_global_arguments=False, context=self.context))
            self.parking_backup = ActionClient(self, BackUp, '/backup', callback_group=self.callback_group)
        self.empty_roundtrip = self.declare_parameter('empty_roundtrip', False).value
        self.scan_at = self.joy_neutral_at = self.odom_at = 0.0
        self.stopped_since = None
        self.marker = None
        self.marker_id = 23
        self.observe_boxes = self.declare_parameter('observe_boxes', False).value
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        if self.marker_audit:
            self.auto_delivery = False
            self._configure_marker_observer()
            self.create_service(Trigger, '/navigation/check_pickup_views',
                                self.check_pickup_views, callback_group=self.callback_group)
            return
        if self.velocity_publisher.topic_name != '/navigation/pickup_stop':
            raise RuntimeError('Pickup stop output must be connected to twist_mux')
        self.permission = self.create_publisher(Bool, '/navigation/pickup_locked', 10)
        if self.mapping_only:
            self.auto_delivery = False
            return
        self.waiting = self._waypoint('waiting')
        self.pickup = self._waypoint('pickup')
        self.auto_delivery = self.declare_parameter('auto_delivery', False).value
        if self.auto_delivery and self.b_marker_pick:
            self.declare_parameter('home_nav_footprint', '')
        self.delivery = (self._waypoint('delivery')
                         if self.auto_delivery or self.empty_roundtrip else None)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose',
                                      callback_group=self.callback_group)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.tree = str(Path(get_package_share_directory('eated_navigation'))
                        / 'config/short_trial.xml')
        if self.navigation_check_b or self.empty_roundtrip:
            self.observation = self._waypoint('observation')
            service = 'check_empty_roundtrip' if self.empty_roundtrip else 'check_route_b'
            if self.stop_after_backup:
                service = 'start_a_backup_trial'
            self.create_service(Trigger, '/navigation/' + service,
                                self.check_route, callback_group=self.callback_group)
        self.roundtrip_pickup_b = self.declare_parameter('roundtrip_pickup_b', False).value
        if self.precision_b or self.roundtrip_pickup_b or self.observe_boxes:
            filename = self.declare_parameter('pickup_localization_map', '').value
            if not filename or not Path(filename).is_file():
                raise ValueError('Pickup B requires its original occupancy map')
            self.localization_map = Path(filename)
            self.set_amcl_pose = self.create_client(
                SetInitialPose, '/set_initial_pose', callback_group=self.callback_group)
            self.refresh_amcl = self.create_client(
                Empty, '/request_nomotion_update', callback_group=self.callback_group)
            self.amcl_stamp_ns = 0
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose',
                                     self._on_amcl_pose, 1)
            self.pickup_approach_tree = str(Path(self.tree).with_name('pickup_b_approach.xml'))
        if self.auto_delivery or self.empty_roundtrip:
            self.path_planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose',
                                             callback_group=self.callback_group)
        if self.auto_delivery or self.empty_roundtrip or self.precision_b:
            self.spinner = ActionClient(self, Spin, '/spin', callback_group=self.callback_group)
        filename = self.declare_parameter('pickup_marker_reference', '').value
        if self.precision_b or filename:
            self.advance = ActionClient(self, DriveOnHeading, '/drive_on_heading',
                                        callback_group=self.callback_group)
        if filename:
            if not hasattr(self, 'spinner'):
                self.spinner = ActionClient(self, Spin, '/spin', callback_group=self.callback_group)
            self._configure_marker_observer()
            self.marker_file = Path(filename)
            self.create_service(Trigger, '/navigation/teach_pickup_marker',
                                self.teach_marker, callback_group=self.callback_group)

        if self.observe_boxes:
            if not self.auto_delivery or not self.marker:
                raise ValueError('Box selection requires delivery and pickup marker references')
            self.coke_alignment = tuple(self.declare_parameter(name, default).value
                                        for name, default in (
                                            ('coke_alignment_tolerance_m', .025),
                                            ('coke_alignment_max_xy_m', .065),
                                            ('coke_alignment_max_z_m', .04)))
            self.observation = self._waypoint('observation')
            b_file = self.declare_parameter('pickup_b_marker_reference', '').value
            self.box_sites = {23: (self.pickup, self.marker_file),
                              24: (self._waypoint('pickup_b'), Path(b_file))}
            self.create_service(Trigger, '/navigation/check_pickup_references',
                                self.check_pickup_references, callback_group=self.callback_group)
        elif self.supervised_a_roundtrip:
            # This route uses the marker offsets in b_view_comparison, without reference files.
            self.box_sites = {23: (self.pickup, None), 24: (self._waypoint('pickup_b'), None)}
            self.global_parking_grid = None
            self.create_subscription(Costmap, '/global_costmap/costmap_raw',
                                     lambda msg: setattr(self, 'global_parking_grid', msg), 1)
        if self.auto_pickup_b:
            self.observation = self._waypoint('observation')
        if self.observe_boxes or self.auto_pickup_b or self.b_view_comparison:
            targets = self.supported_targets if self.supervised_a_roundtrip else ('coke',)
            self.box_clients = {
                target: self.create_client(Trigger, f'/vision/observe_{target}_box',
                                           callback_group=self.callback_group)
                for target in targets}

    def _select_box(self, marker_id):
        self.pickup, self.marker_file = self.box_sites[marker_id]
        self.marker_id = marker_id
        self.marker_pick_site = 'a' if marker_id == 23 else 'b'

    def _configure_marker_observer(self):
        from pickup_marker import MarkerObserver
        view_pose = self.declare_parameter('pickup_marker_view_pose_deg', [math.nan]*4).value
        if len(view_pose) != 4 or not all(map(math.isfinite, view_pose)):
            raise ValueError('Invalid marker camera pose')
        self.marker_view_pose = self._pose_parameter(view_pose)
        self.marker = MarkerObserver(self)

    def _startup_home_sequence(self, operation_id):
        """Wait for the spinning executor to receive joint feedback before the first action."""
        first = None
        deadline = time.monotonic() + 8.
        try:
            while time.monotonic() < deadline:
                self._ensure_active(operation_id)
                now = time.monotonic()
                stamp = self._joint_received_at
                if stamp and now - stamp < .3:
                    if first is None:
                        first = stamp
                    if stamp - first >= 1.:
                        return super()._startup_home_sequence(operation_id)
                else:
                    first = None
                self._sleep_cancelable(.05, operation_id)
            self._fail_operation(operation_id, 'No sustained joint feedback before startup HOME',
                                 auto_home=False)
        except OperationCancelled:
            return

    def _waypoint(self, name):
        point = self.declare_parameter(f'{name}_xy_yaw', [math.nan] * 3).value
        if len(point) != 3 or not all(map(math.isfinite, point)):
            raise ValueError(f'Invalid {name} waypoint')
        return point

    def on_scan(self, message):
        if sum(math.isfinite(r) and message.range_min < r <= message.range_max
               for r in message.ranges) >= 10:
            self.turn_scan = message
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
        if (self.driving or self._depth_pause_at is not None
                or getattr(self, '_awaiting_transit', False)) and not neutral:
            self._previous_buttons = list(message.buttons)
            pressed = [index for index, value in enumerate(message.buttons) if value]
            axes = [round(value, 3) for value in message.axes[:2]]
            self._handle_emergency_stop(
                f'F710 non-neutral sample: drive_axes={axes}, pressed_buttons={pressed}')
            return
        super().joy_callback(message)

    def _map_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException as exc:
            raise FeedbackPending(f'Map transform unavailable: {exc}') from exc
        age = (self.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
        if not -1.2 <= age <= 0.5:
            raise FeedbackPending(f'Map transform is stale: age={age:+.3f}s')
        p, q = transform.transform.translation, transform.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if not all(map(math.isfinite, (p.x, p.y, yaw))):
            raise RuntimeError('Map transform is invalid')
        self._map_stamp = Time.from_msg(transform.header.stamp).nanoseconds
        return p.x, p.y, yaw

    def _check_drive(self, max_depth_age=.75):
        now = time.monotonic()
        if now - self.joy_neutral_at > .5:
            raise RuntimeError('Navigation requires fresh neutral joystick input')
        for name, received in (('scan', self.scan_at), ('odometry', self.odom_at),
                               ('joints', self._joint_received_at)):
            if now - received > .5:
                raise FeedbackPending(f'Navigation {name} age={now - received:.3f}s')
        carrying = self.state == TaskState.DRIVE_TO_DELIVERY
        arm_pose = self.cargo_pose if carrying else self.home_pose
        pose_name = 'CARGO' if carrying else 'HOME'
        if (self._current_joint_positions is None
                or not all(map(math.isfinite, self._current_joint_positions))
                or max(abs(a - b) for a, b in zip(self._current_joint_positions, arm_pose))
                > math.radians(4)):
            raise FeedbackPending(f'Arm feedback is outside the {pose_name} drive envelope')
        # Humble applies ROS remaps to graph queries too. Check the raw DDS topic.
        publishers = self.get_publishers_info_by_topic('rt/cmd_vel', no_mangle=True)
        subscribers = self.get_subscriptions_info_by_topic('rt/cmd_vel', no_mangle=True)
        if ([pub.node_name for pub in publishers] != ['twist_mux']
                or not any(sub.node_name == 'diff_drive_controller' for sub in subscribers)):
            raise RuntimeError('Wheel command path must run exclusively through twist_mux')
        pose = self._map_pose()
        origin = self.alignment_origin
        if getattr(self, '_straight_leg', None) is not None:
            start, distance, corners = self._straight_leg
            along = (self._check_straight_segment(start, distance, corners) if self.driving else
                     straight_progress(start, self._parking_odom(), distance))
            # Compare map feedback to the expected moving position. The ordinary
            # 24 cm alignment guard still applies to localization disagreement.
            origin = (origin[0] + along * math.cos(origin[2]),
                      origin[1] + along * math.sin(origin[2]))
        if origin is not None and math.dist(pose[:2], origin[:2]) > .24:
            raise RuntimeError('Alignment left its allowed local area')
        if self.dock_depth is not None and not self.marker_parking_trial:
            now = time.monotonic()
            cloud_age = now - self.dock_depth.received
            if cloud_age > max_depth_age:
                raise ParkingDepthStale(
                    f'Parking requires fresh RGB-D obstacle returns: cloud gap {cloud_age:.3f}s, '
                    f'image callback gap {now - self.dock_depth.last_input:.3f}s, '
                    f'last frame: {self.dock_depth.last_frame_status}')
        return pose

    def _check_parked_drive(self, operation_id, *, new_depth=False):
        """Keep wheels locked during a short wait for a newer obstacle frame."""
        if getattr(self, 'voice_roundtrip', False):
            return self._wait_transit_pose(operation_id)
        started = time.monotonic()
        while True:
            self._ensure_active(operation_id)
            if (self.driving or self.stopped_since is None or self.stopped_since > started
                    or started - self.stopped_since < .3 or self._manual_drive_enabled):
                raise RuntimeError('Locked stationary wheels required for B parking')
            if self.dock_depth is None or self.marker_parking_trial:
                # Obstacle returns still feed Nav2; this experiment gates on the costmap.
                return self._check_drive()
            try:
                pose = self._check_drive(max_depth_age=.35)
                if new_depth and self.dock_depth.received <= started:
                    raise ParkingDepthStale('Waiting for a new obstacle cloud before motion')
                return pose
            except ParkingDepthStale:
                if time.monotonic() - started >= 2.:
                    raise
                self._sleep_cancelable(.05, operation_id)

    def _base_safety_loop(self):
        with self._lock:
            if self.permission is None:
                return super()._base_safety_loop()
            if self.driving:
                try:
                    pose = self._check_drive()
                    if self._transit_handle is not None:
                        self._transit_last_pose = pose
                        if time.monotonic() > self._transit_deadline:
                            raise FeedbackPending('Navigation leg timed out')
                except FeedbackPending as exc:
                    if self._turn_in_progress:
                        self._lock_navigation()
                        self._turn_pause = str(exc)
                    elif self._transit_handle is None:
                        self._handle_emergency_stop(str(exc))
                    else:
                        self._lock_navigation()
                        self._transit_pause = str(exc)
                        try:
                            self._transit_handle.cancel_goal_async()
                        except Exception as cancel_error:
                            self._handle_emergency_stop(str(cancel_error))
                        self.get_logger().warn(f'Route paused, wheels locked: {exc}')
                except ParkingDepthStale as exc:
                    if self._parking_goal is None:
                        self._handle_emergency_stop(str(exc))
                    else:
                        self._lock_navigation()
                        self._depth_pause_at = time.monotonic()
                        try:
                            self._parking_goal.cancel_goal_async()
                        except Exception as cancel_error:
                            self._handle_emergency_stop(str(cancel_error))
                        self.get_logger().warn(f'Parking paused with wheels locked: {exc}')
                except Exception as exc:
                    self._handle_emergency_stop(str(exc))
            elif self._depth_pause_at is not None:
                try:
                    if time.monotonic() - self._depth_pause_at >= DEPTH_RECOVERY_SEC:
                        raise RuntimeError('Depth pause exceeded 2 seconds')
                    self._check_drive()
                except ParkingDepthStale:
                    pass  # Keep the base locked while the worker confirms recovery.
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
            self._depth_pause_at = None
            super()._handle_emergency_stop(source)

    def _require_pose(self, actual, expected, distance, heading):
        xy_error = math.dist(actual[:2], expected[:2])
        yaw_error = abs(math.remainder(actual[2] - expected[2], math.tau))
        if xy_error > distance or yaw_error > heading:
            raise RuntimeError(
                f'Robot pose is outside the waypoint tolerance: xy={xy_error:.3f} m '
                f'(limit {distance:.3f}), yaw={math.degrees(yaw_error):.1f} deg '
                f'(limit {math.degrees(heading):.1f})')

    def command_callback(self, message):
        """Dispatch fetch requests supported by the active route."""
        action = message.action.strip().lower()
        target = message.target_class.strip().lower()
        if self.mapping_only and action == 'fetch':
            self._publish_command_status(False, action, target, 'Manual mapping is active')
            return
        if self.stop_after_backup and action == 'fetch':
            self._publish_command_status(False, action, target, 'Use /navigation/start_a_backup_trial')
            return
        if self.voice_roundtrip and action == 'fetch':
            if target not in self.box_clients:
                allowed = ', '.join(self.box_clients)
                self._publish_command_status(False, action, target, f'This route accepts: {allowed}')
                return
            accepted, reason = self._start_checked_route(target)
            self._publish_command_status(accepted, action, target, reason)
            return
        if (self.navigation_check_b or self.empty_roundtrip) and action == 'fetch':
            self._publish_command_status(False, action, target, 'Navigation-only trial')
            return
        if self.marker_audit and action == 'fetch':
            self._publish_command_status(False, action, target, 'Use check_pickup_views service')
            return
        if (self.auto_delivery or self.auto_pickup_b) and action == 'fetch' and target != 'coke':
            self._publish_command_status(False, action, target, 'This route accepts coke only')
            return
        if self.marker and action == 'fetch':
            try:
                if self.observe_boxes:
                    for marker_id, (waypoint, filename) in self.box_sites.items():
                        self._read_marker_reference(marker_id, waypoint, filename)
                else:
                    self._marker_reference()
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self._publish_command_status(False, action, target, f'Teach pickup marker: {exc}')
                return
        super().command_callback(message)

    def check_route(self, request, response):
        """Start the configured route using the same checks as a voice command."""
        response.success, response.message = self._start_checked_route()
        return response

    def _start_checked_route(self, target='coke'):
        """Claim the stationary base and start one worker, atomically."""
        with self._lock:
            if self.state != TaskState.IDLE:
                return False, 'Controller must be IDLE'
            worker = self._empty_roundtrip_sequence if self.empty_roundtrip else self._check_route_b_sequence
            reason = 'Guarded navigation route started'
            try:
                origin = self.observation if self.start_at_observation else self.waiting
                if self.assume_observation or self.supervised_a_roundtrip:
                    self._check_drive()
                elif self.view_stage_start:
                    self._require_pose(self._check_drive(), self.view_stage_start, .08, .16)
                elif self.resume_b_parking:
                    self._require_pose(self._check_drive(), self.parking_start, .07, .14)
                else:
                    self._require_pose(self._check_drive(), origin, .15, .20)
                if (self.stopped_since is None
                        or time.monotonic() - self.stopped_since < .3):
                    raise RuntimeError('Robot must be stationary at the selected start waypoint')
            except Exception as exc:
                can_wait = isinstance(exc, FeedbackPending) or str(exc).startswith((
                    'Robot pose is outside the waypoint tolerance', 'Robot must be stationary'))
                if not self.voice_roundtrip or not can_wait:
                    return False, str(exc)
                worker = self._wait_for_route_start
                feedback = 'stationary feedback' if self.supervised_a_roundtrip else 'the registered start'
                reason = f'Waiting at rest for {feedback}: {exc}'
            if self.voice_roundtrip:
                self.current_target_class = target
                self.last_object_point = None
                self._publish_target()
            self._set_manual_drive(False, force=True)
            self._set_state(TaskState.DRIVE_TO_PICKUP)
            self._start_operation(worker)
            return True, reason

    def _wait_for_route_start(self, op):
        origin = self.observation if self.start_at_observation else self.waiting
        try:
            while True:
                pose = self._wait_transit_pose(op)
                if self.supervised_a_roundtrip or (
                        math.dist(pose[:2], origin[:2]) <= .15 and
                        abs(math.remainder(pose[2]-origin[2], math.tau)) <= .20):
                    self._check_route_b_sequence(op)
                    return
                self._sleep_cancelable(1., op)
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(op, f'Waiting start interrupted: {exc}', auto_home=False)

    def _empty_roundtrip_sequence(self, operation_id):
        """Keep the arm at HOME and require a verified stop at every waypoint."""
        if not self._drive_to_waypoint(operation_id, self.waiting, self.observation,
                                       carrying=False, waypoint_label='observation'):
            return
        if self.roundtrip_pickup_b:
            if not self._arrive_pickup_b(operation_id):
                return
        elif not self._drive_to_waypoint(operation_id, self.observation, self.pickup,
                                         carrying=False, waypoint_label='pickup A'):
            return
        for origin, destination, label in ((self.pickup, self.delivery, 'delivery'),
                                           (self.delivery, self.waiting, 'waiting')):
            if not self._drive_to_waypoint(operation_id, origin, destination, carrying=False,
                                           waypoint_label=label, turn_before_departure=True):
                return
        with self._lock:
            self._set_state(TaskState.IDLE, operation_id)
            self._set_manual_drive(True, force=True)
            self.get_logger().info('Empty roundtrip complete; stopped at waiting')

    def _check_route_b_sequence(self, operation_id):
        if self.b_view_comparison:
            from b_view_comparison import run_comparison
            try:
                run_comparison(self, operation_id, ParkingReplan)
            except OperationCancelled:
                return
            except Exception as exc:
                self._fail_operation(operation_id, f'{self.marker_pick_site.upper()} marker trial stopped: {str(exc) or type(exc).__name__}', auto_home=False)
            return
        if self.marker_parking_trial:
            from marker_parking_trial import run_trial
            try:
                run_trial(self, operation_id)
                self._set_state(TaskState.IDLE, operation_id)
            except OperationCancelled:
                return
            except Exception as exc:
                reason = str(exc) or type(exc).__name__
                self._fail_operation(operation_id, f'Marker trial interrupted: {reason}', auto_home=False)
            return
        if not (self.start_at_observation or self.resume_b_parking) and not self._drive_to_waypoint(
                operation_id, self.waiting, self.observation, carrying=False,
                waypoint_label='observation'):
            return
        if self._arrive_pickup_b(operation_id):
            with self._lock:
                self._set_state(TaskState.IDLE, operation_id)
                self.get_logger().info('Route B complete; robot stopped at pickup B')

    def _arrive_pickup_b(self, operation_id):
        # Stop short to localize before planning against the final pickup footprint.
        x, y, yaw = self.pickup
        standoff = .30 if self.precision_b else .10
        staging = (x - standoff * math.cos(yaw), y - standoff * math.sin(yaw), yaw)
        if not self.resume_b_parking and not self._drive_to_waypoint(
                operation_id, self.observation, staging, carrying=False,
                waypoint_label='pickup B staging', behavior_tree=self.pickup_approach_tree,
                position_only=True):
            return False
        try:
            if self.precision_b:
                return self._dock_pickup_b(operation_id)
            for attempt in range(3):
                observed = self._localize_stopped(operation_id)
                self._report_waypoint_stop('pickup B lidar before heading', observed, self.pickup)
                if math.dist(observed[:2], self.pickup[:2]) <= .04:
                    self._finish_pickup_b_heading(operation_id)
                    final = self._localize_stopped(operation_id)
                    self._report_waypoint_stop('pickup B lidar after heading', final, self.pickup)
                    if (math.dist(final[:2], self.pickup[:2]) <= .04
                            and abs(math.remainder(final[2] - yaw, math.tau)) <= .12):
                        return True
                if attempt == 2:
                    raise RuntimeError('Pickup B outside lidar arrival tolerance (4 cm / 0.12 rad)')
                start = self._check_drive()
                if not self._drive_to_waypoint(
                        operation_id, start, self.pickup, carrying=False,
                        waypoint_label='pickup B final', behavior_tree=self.pickup_approach_tree,
                        position_only=True):
                    return False
        except OperationCancelled:
            return False
        except Exception as exc:
            self._fail_operation(operation_id, f'Pickup B localization/arrival failed: {exc}',
                                 auto_home=False)
            return False

    def _dock_pickup_b(self, operation_id):
        """Correct between short collision-checked motions, verifying the original waypoint."""
        backup_starts = []
        close_resume = False
        moves = 0
        depth_pauses = 0
        consecutive_pauses = 0
        centerline_rechecked = False
        last_final_distance = None

        def move(kind, amount):
            nonlocal moves, last_final_distance, consecutive_pauses
            if moves >= 22:
                distance = math.dist(observed[:2], self.pickup[:2])
                if (moves >= 26 or kind != 'advance' or not 0. < amount <= .045
                        or distance > .12
                        or abs(math.remainder(observed[2] - self.pickup[2], math.tau)) > .035
                        or (last_final_distance is not None
                            and distance >= last_final_distance - .003)):
                    raise RuntimeError('B parking did not converge within the correction limit')
                last_final_distance = distance
            if kind == 'back_up':
                if close_resume:
                    raise CenterlineCorrectionUnavailable('No further reverse correction at final approach')
                if backup_starts and (
                        len(backup_starts) >= 2 or self.resume_b_parking
                        or not b_repeat_correction(backup_starts[0], observed, self.pickup)):
                    raise CenterlineCorrectionUnavailable('B parking reverse correction limit reached')
                backup_starts.append(observed)
            if kind == 'advance' and math.dist(observed[:2], self.pickup[:2]) <= .085:
                self._wait_for_final_clearance(operation_id, amount)
            moves += 1
            self._parking_motion(operation_id, kind, amount)
            consecutive_pauses = 0

        while True:
            observed = self._localize_stopped(operation_id)
            if moves == 0:
                close_resume = (math.dist(observed[:2], self.pickup[:2]) <= .125
                                and self.resume_b_parking)
            self._report_waypoint_stop('pickup B stationary lidar', observed, self.pickup)
            try:
                legs = b_centerline_actions(observed, self.pickup)
                if legs:
                    if len(legs) > 1 and moves + len(legs) > 22:
                        raise RuntimeError('B parking did not converge within the correction limit')
                    for kind, amount in legs:
                        move(kind, amount)
                    continue
                kind, amount = b_parking_step(observed, self.pickup)
                if kind == 'done':
                    return True
                before = self._parking_odom() if kind == 'spin' else None
                move(kind, amount)
                if before is None or moves >= 22:
                    continue
                # A pure turn cannot shift the axle sideways by several centimeters.
                # Verify the turn with wheel odometry before completing its short straight leg.
                after = self._parking_odom()
                turn = math.remainder(after[2] - before[2], math.tau)
                if (math.dist(before[:2], after[:2]) > .015
                        or abs(math.remainder(turn - amount, math.tau)) > .055):
                    continue
                aligned = (*observed[:2], observed[2] + turn)
                following, distance = b_parking_step(aligned, self.pickup)
                if following == 'advance':
                    move(following, min(distance, .075))
            except CenterlineCorrectionUnavailable:
                if centerline_rechecked:
                    raise
                centerline_rechecked = True
                self.get_logger().info('Holding position for a fresh B scan before deciding whether to continue')
            except ParkingReplan:
                depth_pauses += 1
                consecutive_pauses += 1
                if consecutive_pauses > 2 or depth_pauses > 4:
                    raise RuntimeError('Repeated depth interruptions during pickup B parking')
                # Discard every remaining leg, including a queued turn or advance.
                # Localize at rest before computing another collision-checked goal.

    def _parking_cells(self, grid, frame, max_age_ns):
        """Read axis-aligned costmap cells in their published frame."""
        import numpy as np

        if grid is None or grid.header.frame_id != frame:
            return None
        stamp = Time.from_msg(grid.header.stamp).nanoseconds
        if not 0 <= self.get_clock().now().nanoseconds - stamp < max_age_ns:
            return None
        meta = grid.metadata
        q = meta.origin.orientation
        if abs(q.w) < .999999 or max(abs(q.x), abs(q.y), abs(q.z)) > .00001:
            raise RuntimeError(f'Unexpected rotated {frame} grid during final approach')
        cells = np.frombuffer(grid.data, dtype=np.uint8).reshape(meta.size_y, meta.size_x)
        return stamp, cells, meta.resolution, (meta.origin.position.x, meta.origin.position.y)

    def _parking_scene(self, after=-1):
        """Snapshot one fresh local grid and its measured footprint in odom."""
        grid, foot = self._parking_cells(self.parking_grid, 'odom', 750_000_000), self.parking_polygon
        if grid is None or foot is None or foot.header.frame_id != 'odom':
            return None
        foot_stamp = Time.from_msg(foot.header.stamp).nanoseconds
        if (min(grid[0], foot_stamp) <= after
                or not 0 <= self.get_clock().now().nanoseconds - foot_stamp < 500_000_000):
            return None
        pts = [(p.x, p.y) for p in foot.polygon.points]
        return (*grid, pts)

    def _clearance_sample(self, distance, reversing, *, after=-1, moving=None):
        """Return the stamp and swept-footprint verdict of a fresh odom grid."""
        scene = self._parking_scene(after)
        if scene is None:
            return None
        stamp, cells, resolution, origin, pts = scene
        if moving is None:
            yaw = self._parking_odom()[2]
        else:
            # A published footprint can lag the wheels. Project the measured
            # at-rest polygon to current odometry before sweeping to the goal.
            pts, yaw = moving
        heading = yaw + (math.pi if reversing else 0.)
        free = clear_forward_footprint(cells, resolution, origin, pts, heading, distance)
        return stamp, free, pts

    def _check_straight_segment(self, start, signed_distance, corners):
        pose = self._parking_odom()
        along = straight_progress(start, pose, signed_distance)
        direction = math.copysign(1., signed_distance)
        remaining = max(.001, direction * (signed_distance - along))
        sweep = min(remaining, FORWARD_LOOKAHEAD_M) if signed_distance > 0. else remaining
        sample = self._clearance_sample(sweep, signed_distance < 0.,
                                        moving=(move_footprint(corners, start, pose), pose[2]))
        if sample is None:
            raise FeedbackPending('Straight parking costmap or footprint is missing/stale')
        if not sample[1]:
            raise FeedbackPending(f'Obstacle or unknown space in the next {sweep:.3f} m')
        return along

    def _wait_for_final_clearance(self, operation_id, distance, *, reversing=False, reroute=False):
        """Require two newly published clear grids at rest before the final approach."""
        since = self.get_clock().now().nanoseconds
        deadline = time.monotonic() + 5.
        next_log = deadline
        last = since
        clear = 0
        blocked = 0
        while getattr(self, 'voice_roundtrip', False) or time.monotonic() < deadline:
            self._check_parked_drive(operation_id)
            sample = self._clearance_sample(distance, reversing, after=since)
            if time.monotonic() >= next_log:
                if sample is None:
                    reason = 'no fresh costmap/footprint pair'
                elif not sample[1]:
                    reason = f'obstacle or unknown space in the next {distance:.3f} m'
                else:
                    reason = 'waiting for a second distinct clear grid'
                if reroute:
                    raise ParkingReplan(reason)
                self.get_logger().warn(f'Wheels locked: {reason}')
                next_log = time.monotonic() + 10.
            if sample is not None and sample[0] > last:
                last, free, corners = sample
                clear = clear + 1 if free else 0
                blocked = 0 if free else blocked + 1
                if reroute and blocked >= 2:
                    raise ParkingReplan('Two fresh grids obstruct the selected straight entry')
                if clear == 2:
                    return corners
            self._sleep_cancelable(.06, operation_id)
        raise RuntimeError('Final approach footprint not confirmed clear on two new local grids')

    def _parking_odom(self):
        tf = self.tf_buffer.lookup_transform('odom', 'base_link', Time())
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if not -.05 <= age <= .5:
            raise RuntimeError('Stale wheel transform during B parking')
        t, q = tf.transform.translation, tf.transform.rotation
        pose = t.x, t.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        if not all(map(math.isfinite, pose)):
            raise RuntimeError('Invalid wheel pose during B parking')
        return pose

    def _turn_from_scan(self, op, amount):
        from scan_guarded_turn import run_turn
        return run_turn(self, op, amount)

    def _parking_motion(self, operation_id, kind, amount, *, continuous=False, reroute=False):
        if continuous:
            limit = .12 if kind == 'back_up' else .50
            if kind not in ('advance', 'back_up') or not 0. < amount <= limit:
                raise ValueError('Invalid continuous parking distance')
            sweep = min(amount, FORWARD_LOOKAHEAD_M) if kind == 'advance' else amount
            corners = self._wait_for_final_clearance(operation_id, sweep, reversing=kind == 'back_up',
                                                     reroute=reroute)
        if kind == 'spin' and self.scan_turn_pub is not None:
            if not self.voice_roundtrip:
                return self._turn_from_scan(operation_id, amount)
            self._awaiting_transit = self._turn_in_progress = True
            self._turn_pause = None
            try:
                self._turn_from_scan(operation_id, amount)
                return
            except (OperationCancelled, ActionOutcomeUnknown):
                raise
            except RuntimeError as exc:
                if not isinstance(exc, FeedbackPending) and str(exc) not in (
                        'Stale lidar during staging turn', 'Insufficient lidar returns during staging turn',
                        'Live lidar return inside swept HOME footprint', 'Staging rotation timed out'):
                    raise
                self.get_logger().warn(f'Rotation paused: {exc}')
                self._wait_transit_pose(operation_id)
                raise ParkingReplan() from exc
            finally:
                self._awaiting_transit = self._turn_in_progress = False
                self._turn_pause = None
        if kind == 'spin':
            client, goal = self.spinner, Spin.Goal()
            goal.target_yaw = amount
            timeout = 22
        else:
            client, goal = ((self.parking_backup, BackUp.Goal()) if kind == 'back_up'
                            else (self.advance, DriveOnHeading.Goal()))
            goal.target.x = -amount if kind == 'back_up' else amount
            goal.speed = .025 if kind == 'advance' and amount < .035 else .045
            timeout = max(12, math.ceil(amount / goal.speed) + 6) if continuous else 12
        label = f'pickup {self.marker_pick_site.upper()} parking {kind}'
        self._wait_for_server(client, label, operation_id)
        start = self._check_parked_drive(operation_id, new_depth=True)
        leg = (self._parking_odom(), goal.target.x, corners) if continuous else None
        goal.time_allowance.sec = timeout
        self.get_logger().info(f'{label}: {amount:+.4f}')
        try:
            self._execute_base_action(client, goal, operation_id, label, timeout + 2,
                                      alignment_origin=start, parking=True, straight_leg=leg)
        finally:
            with self._lock:
                self.alignment_origin = None

    def _on_amcl_pose(self, message):
        stamp = message.header.stamp
        if message.header.frame_id == 'map':
            self.amcl_stamp_ns = stamp.sec * 10**9 + stamp.nanosec

    def _refresh_staging_prior(self, operation_id, prior, check_stationary):
        """Let AMCL process real stationary scans before retrying the staging map match."""
        if not self.refresh_amcl.service_is_ready():
            raise RuntimeError('AMCL stationary update unavailable')
        initial_stamp = self.amcl_stamp_ns
        for _ in range(5):
            check_stationary()
            self._wait_future(self.refresh_amcl.call_async(Empty.Request()),
                              operation_id, 'AMCL staging update', 2.)
            self._sleep_cancelable(.65, operation_id)
        check_stationary()
        updated = self._check_parked_drive(operation_id)
        if (self.amcl_stamp_ns <= initial_stamp or math.dist(updated[:2], prior[:2]) > .10
                or abs(math.remainder(updated[2] - prior[2], math.tau)) > .12):
            raise RuntimeError('No fresh, bounded AMCL estimate at staging')
        return updated

    def _localize_stopped(self, operation_id, *, marker_prior=None):
        """Compare fresh scans with the original map while the base is stationary."""
        prior = self._check_parked_drive(operation_id)
        started = time.monotonic()
        if self.stopped_since is None or started - self.stopped_since < .3:
            raise RuntimeError('Stationary odometry required for pickup localization')

        def check_stationary():
            self._ensure_active(operation_id)
            now = time.monotonic()
            if (self.driving or self.stopped_since is None or self.stopped_since > started
                    or now - min(self.odom_at, self.joy_neutral_at, self.scan_at) > .5):
                raise RuntimeError('Pickup localization interrupted by motion or stale feedback')
            self._sleep_cancelable(.05, operation_id)

        scripts = Path(__file__).resolve().parents[1] / 'navigation'
        anchors = self.localization_map.with_name(self.localization_map.stem + '_pickup_b_scans.npz')
        if marker_prior is None and self.precision_b and anchors.is_file() and near_b_reference(prior, self.pickup):
            matcher = scripts / 'estimate_b_parking_pose.py'
            options = ['--target', *map(str, self.pickup)]
        else:
            matcher = scripts / 'estimate_waiting_pose.py'
            options = ['--scans', '3']
        with TemporaryDirectory() as directory:
            output = Path(directory) / 'match.json'
            check_stationary()
            for attempt in range(2):
                try:
                    run_pose_estimator(
                        [sys.executable, str(matcher), '--map', str(self.localization_map),
                         '--near', *map(str, prior), *options, '--output', str(output)],
                        check_stationary)
                    reports = json.loads(output.read_text())
                    observed = confirmed_scan_pose(reports, prior if marker_prior is None else marker_prior)
                    if marker_prior is not None:
                        # The lidar search above uses AMCL, independently of the marker.
                        self._require_pose(observed, prior, .22, .18)
                        self._require_pose(observed, marker_prior, .065, .14)
                    break
                except (ValueError, subprocess.CalledProcessError) as exc:
                    if attempt:
                        raise
                    self.get_logger().warn(f'Stationary match rejected; acquiring fresh scans: {exc}')
                    check_stationary()
                    if self.precision_b and matcher.name == 'estimate_waiting_pose.py':
                        prior = self._refresh_staging_prior(operation_id, prior, check_stationary)
        check_stationary()
        self._report_waypoint_stop('pickup B scan vs AMCL', observed, prior)
        current = self._check_parked_drive(operation_id)
        if (math.dist(current[:2], observed[:2]) <= .025
                and abs(math.remainder(current[2] - observed[2], math.tau)) <= .04):
            return observed
        if not (self.set_amcl_pose.service_is_ready() and self.refresh_amcl.service_is_ready()):
            raise RuntimeError('AMCL correction services unavailable')
        check_stationary()
        with self._lock:
            self._ensure_active(operation_id)
            sent = self.get_clock().now()
            request = scan_pose_request(observed, sent.to_msg())
            future = self.set_amcl_pose.call_async(request)
        self._wait_future(future, operation_id, 'AMCL pose correction', 3.)
        # AMCL can publish once from an in-flight pre-reset scan, then stay silent at rest.
        self._sleep_cancelable(.4, operation_id)
        check_stationary()
        self._wait_future(self.refresh_amcl.call_async(Empty.Request()),
                          operation_id, 'AMCL stationary update', 3.)
        deadline = time.monotonic() + 4.
        while time.monotonic() < deadline:
            check_stationary()
            if self.amcl_stamp_ns > sent.nanoseconds:
                actual = self._map_pose()
                if (math.dist(actual[:2], observed[:2]) <= .035
                        and abs(math.remainder(actual[2] - observed[2], math.tau)) <= .06):
                    return observed
        raise RuntimeError('AMCL did not confirm the stopped scan pose')

    def _finish_pickup_b_heading(self, operation_id):
        with self._lock:
            self._ensure_active(operation_id)
            actual = self._check_drive()
            self._require_pose(actual, self.pickup, .10, math.pi)
        turn = math.remainder(self.pickup[2] - actual[2], 2 * math.pi)
        if abs(turn) > .07:
            self._wait_for_server(self.spinner, 'Nav2 Spin', operation_id)
            goal = Spin.Goal()
            goal.target_yaw = turn
            goal.time_allowance.sec = 24
            self._execute_base_action(self.spinner, goal, operation_id, 'pickup B heading', 26.)
            actual = self._map_pose()
        self._require_pose(actual, self.pickup, .10, .18)
        self._report_waypoint_stop('pickup B heading (AMCL)', actual, self.pickup)

    def _restore_state_authority(self):
        with self._lock:
            if (self.auto_delivery or self.auto_pickup_b) and self.state == TaskState.DRIVE_TO_PLACE:
                self._set_manual_drive(False, force=True)
                return
            super()._restore_state_authority()

    def _recognition_pick_sequence(self, operation_id):
        self.aligned_pickup = None
        try:
            origin = self.waiting
            if self.auto_pickup_b and self.resume_b_parking:
                self._require_pose(self._check_parked_drive(operation_id), self.parking_start,
                                   .07, .14)
            elif self.observe_boxes or self.auto_pickup_b:
                if not self._drive_to_waypoint(operation_id, origin, self.observation,
                                               carrying=False, waypoint_label='observation'):
                    return
                marker_id = self._observe_box_at_stop(operation_id)
                with self._lock:
                    self._ensure_active(operation_id)
                    if self.auto_pickup_b:
                        if marker_id != 24:
                            raise RuntimeError(f'Expected coke at B (24), observed {marker_id}')
                    else:
                        self._select_box(marker_id)
                origin = self.observation
            reference = self._marker_reference() if self.marker else None
            if self.auto_pickup_b or (self.observe_boxes and self.marker_id == 24):
                if not self._arrive_pickup_b(operation_id):
                    return
            elif not self._drive_to_waypoint(operation_id, origin, self.pickup, carrying=False):
                return
            if self.marker and not self._align_pickup(operation_id, reference['marker_in_base']):
                return
            with self._lock:
                self._set_state(TaskState.MOVE_TO_RECOGNITION, operation_id)
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(operation_id, f'Pickup observation or alignment failed: {exc}',
                                 auto_home=False)
            return
        if self.marker:
            super()._recognition_pick_sequence(operation_id, recognition_ready=True)
        else:
            super()._recognition_pick_sequence(operation_id)

    def _observe_box_at_stop(self, operation_id):
        """Try the parked HOME view, then a stationary marker view if inconclusive."""
        target = self.current_target_class if self.supervised_a_roundtrip else 'coke'
        client = self.box_clients[target]
        deadline = time.monotonic() + 5.
        while not client.service_is_ready():
            if time.monotonic() >= deadline:
                raise RuntimeError('Box observation service unavailable')
            self._sleep_cancelable(.1, operation_id)
        views = (False,) if self.auto_pickup_b or self.b_view_comparison else (False, True)
        if getattr(self, 'voice_roundtrip', False):
            from itertools import repeat
            views = repeat(False)
        for tilted in views:
            if tilted:
                self._move_marker_arm(self.marker_view_pose, operation_id, 'MARKER_VIEW')
            self._sleep_cancelable(self.recognition_settle, operation_id)
            self._ensure_active(operation_id)
            future = client.call_async(Trigger.Request())
            reply = self._wait_future(future, operation_id, 'box observation', 65.)
            if tilted:
                self._move_marker_arm(self.home_pose, operation_id, 'HOME')
            if reply.success and reply.message in ('23', '24'):
                self.get_logger().info(f'Observed {target} at marker {reply.message}')
                return int(reply.message)
            if reply.success or not reply.message.startswith('No consensus:'):
                raise RuntimeError(reply.message)
            self.get_logger().warn(reply.message)
        raise RuntimeError(f'Could not identify the {target} box from the observation position')

    def _marker_reference(self):
        return self._read_marker_reference(self.marker_id, self.pickup, self.marker_file)

    def _read_marker_reference(self, marker_id, waypoint, filename):
        from pickup_marker import MARKER_SIDE_M
        data = json.loads(filename.read_text())
        pose = tuple(float(value) for value in data['marker_in_base'])
        if (data['id'] != marker_id or data['side_m'] != MARKER_SIDE_M
                or data['pickup_waypoint'] != list(waypoint)
                or data.get('marker_view_pose_rad') != list(self.marker_view_pose)
                or len(pose) != 3 or not all(map(math.isfinite, pose))):
            raise ValueError('Marker record does not match the configured pickup')
        if self.observe_boxes:
            from pickup_marker import object_shift
            taught = data.get('coke_surface_in_base', ())
            object_shift(taught, taught, *self.coke_alignment)
            if data.get('recognition_pose_rad') != list(self.recognition_pose):
                raise ValueError('Teach the can again for the current recognition pose')
        data['marker_in_base'] = pose
        return data

    def check_pickup_references(self, request, response):
        """Report all missing or outdated teaching files without moving the robot."""
        problems = []
        for marker_id, (pose, filename) in self.box_sites.items():
            try:
                self._read_marker_reference(marker_id, pose, filename)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                problems.append(f'{marker_id} ({filename.name}): {exc}')
        response.success = not problems
        response.message = ' / '.join(problems) if problems else 'A (23) and B (24) ready'
        return response

    def teach_marker(self, request, response):
        """Start marker teaching only at the stopped pickup waypoint."""
        with self._lock:
            if self.state != TaskState.IDLE:
                response.message = 'Controller must be IDLE'
                return response
            try:
                pose = self._check_drive()
                if self.observe_boxes:
                    marker_id = min(self.box_sites, key=lambda key: math.dist(
                        pose[:2], self.box_sites[key][0][:2]))
                    self._require_pose(pose, self.box_sites[marker_id][0], .18, .26)
                    self._select_box(marker_id)
                else:
                    self._require_pose(pose, self.pickup, .18, .26)
                if self.stopped_since is None or time.monotonic()-self.stopped_since < .3:
                    raise ValueError('Stop at the desired pickup pose')
            except Exception as exc:
                response.message = str(exc)
                return response
            self._set_manual_drive(False, force=True)
            self._set_state(TaskState.ALIGN_PICKUP)
            if self.observe_boxes:
                self.current_target_class = 'coke'
                self._publish_target()
            self._start_operation(self._teach_marker_sequence)
        response.success = True
        response.message = 'Teaching started; watch control.log for the saved reference'
        return response

    def _observe_marker(self, operation_id):
        self._move_marker_arm(self.marker_view_pose, operation_id, 'MARKER_VIEW')
        self._sleep_cancelable(self.recognition_settle, operation_id)
        return self.marker.observe(operation_id, self.marker_id)

    def check_pickup_views(self, request, response):
        """Check both camera poses while the robot is stopped."""
        with self._lock:
            now = time.monotonic()
            if (self.state != TaskState.IDLE or self.stopped_since is None
                    or now - self.stopped_since < .3 or now - self.odom_at > .5
                    or now - self.joy_neutral_at > .5):
                response.message = 'Requires IDLE, stationary wheels and neutral F710'
                return response
            self.current_target_class = 'coke'
            self._publish_target()
            self._set_manual_drive(False, force=True)
            self._set_state(TaskState.ALIGN_PICKUP)
            self._start_operation(self._check_pickup_views_sequence)
        response.success = True
        response.message = 'View audit started; watch control.log'
        return response

    def _check_pickup_views_sequence(self, operation_id):
        try:
            self._move_marker_arm(self.marker_view_pose, operation_id, 'MARKER_VIEW')
            self._sleep_cancelable(self.recognition_settle, operation_id)
            try:
                marker = self.marker.observe(operation_id)
                self.get_logger().info(f'MARKER_VIEW PASS: ID 23 pose={marker}')
            except OperationCancelled:
                raise
            except RuntimeError as exc:
                self.get_logger().warn(f'MARKER_VIEW FAIL: {exc}')
            self._set_state(TaskState.MOVE_TO_RECOGNITION, operation_id)
            self._move_marker_arm(self.recognition_pose, operation_id, 'RECOGNITION')
            self._sleep_cancelable(self.recognition_settle, operation_id)
            self._set_state(TaskState.VISION_SEARCH, operation_id)
            try:
                result = self._find_object(operation_id)
                self.get_logger().info(
                    f'COKE_VIEW PASS: position=({result.x:.3f}, {result.y:.3f}, {result.z:.3f})')
            except (OperationCancelled, ActionOutcomeUnknown):
                raise
            except RuntimeError as exc:
                self.get_logger().warn(f'COKE_VIEW FAIL: {exc}')
            self._set_state(TaskState.RETURN_HOME, operation_id)
            self._move_marker_arm(self.home_pose, operation_id, 'HOME')
            self._finish_task(operation_id)
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(operation_id, f'Pickup views audit failed: {exc}',
                                 auto_home=False)

    def _move_marker_arm(self, positions, operation_id, label):
        """Plan marker-specific arm transitions with MoveIt collision checks."""
        self._wait_for_server(self.move_group_client, 'MoveIt', operation_id)
        goal = MoveGroup.Goal()
        goal.request.group_name = self.move_group_name
        goal.request.allowed_planning_time = self.moveit_planning_time
        goal.request.num_planning_attempts = 3
        goal.request.max_velocity_scaling_factor = self.moveit_velocity_scale
        goal.request.max_acceleration_scaling_factor = self.moveit_acceleration_scale
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=angle, tolerance_above=.01,
                            tolerance_below=.01, weight=1.)
            for name, angle in zip(self.JOINT_NAMES, positions)
        ])]
        handle = self._send_goal(self.move_group_client, goal, operation_id, label)
        result = self._wait_result(handle, operation_id, label)
        if (result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'MoveIt {label} failed: error={result.result.error_code.val}')
        self._verify_trajectory_arrival(
            result.result.planned_trajectory.joint_trajectory, operation_id, label)

    def _teach_marker_sequence(self, operation_id):
        from pickup_marker import MARKER_SIDE_M
        from tempfile import NamedTemporaryFile
        try:
            marker = self._observe_marker(operation_id)
            record = {'id': self.marker_id, 'side_m': MARKER_SIDE_M,
                      'pickup_waypoint': list(self.pickup), 'marker_in_base': marker,
                      'marker_view_pose_rad': list(self.marker_view_pose)}
            if self.observe_boxes:
                self._move_marker_arm(self.recognition_pose, operation_id, 'RECOGNITION')
                self._sleep_cancelable(self.recognition_settle, operation_id)
                result = super()._find_object(operation_id)
                point = (result.x, result.y, result.z)
                pick, approach = self._profile_pick_targets(point, operation_id)
                joints = self._send_cartesian_pose(approach, operation_id, 'TEACH_APPROACH',
                                                   plan_only=True)
                self._send_cartesian_pose(pick, operation_id, 'TEACH_PICK', plan_only=True,
                                          start_joints=joints)
                record.update(coke_surface_in_base=point,
                              recognition_pose_rad=list(self.recognition_pose))
            self._move_marker_arm(self.home_pose, operation_id, 'HOME')
            with self._lock:
                self._ensure_active(operation_id)
                with NamedTemporaryFile(mode='w', dir=self.marker_file.parent,
                                        delete=False) as output:
                    json.dump(record, output, indent=2)
                    output.write('\n')
                Path(output.name).replace(self.marker_file)
                self.get_logger().info(f'Pickup marker reference saved: {self.marker_file}')
                self._finish_task(operation_id)
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(operation_id, f'Pickup marker teaching failed: {exc}',
                                 auto_home=False)

    def _align_pickup(self, operation_id, reference):
        from pickup_marker import compose, correction
        for attempt in range(3):
            with self._lock:
                self._set_state(TaskState.ALIGN_PICKUP, operation_id)
            marker = self._observe_marker(operation_id)
            shift = correction(marker, reference)
            distance = math.hypot(*shift[:2])
            self.get_logger().info(
                f'ArUco alignment {attempt}: offset={distance:.3f} m, '
                f'yaw={math.degrees(shift[2]):+.1f} deg')
            start = self._map_pose()
            if distance <= .025 and abs(shift[2]) <= .06:
                self._move_marker_arm(self.recognition_pose, operation_id, 'RECOGNITION')
                self.aligned_pickup = start
                return True
            if attempt == 2 or distance > .15 or abs(shift[2]) > .25:
                raise RuntimeError('Marker correction exceeded limits or did not converge')
            destination = compose(start, shift)
            self._require_pose(destination, self.pickup, .20, .26)
            self._move_marker_arm(self.home_pose, operation_id, 'HOME')
            if not self._drive_to_waypoint(operation_id, start, destination, carrying=False,
                                           alignment=True):
                return False
        return False

    def _find_object(self, operation_id):
        while True:
            try:
                result = super()._find_object(operation_id)
                break
            except (ActionOutcomeUnknown, OperationCancelled):
                raise
            except RuntimeError as exc:
                if not self.voice_roundtrip or 'recognition timed out' not in str(exc).lower():
                    raise
                self.get_logger().warn(f'Reobserving {self.current_target_class} with parked arm: {exc}')
                self._sleep_cancelable(.5, operation_id)
        if not self.observe_boxes:
            return result
        from pickup_marker import compose, object_shift
        taught = self._marker_reference()['coke_surface_in_base']
        shift = object_shift((result.x, result.y, result.z), taught, *self.coke_alignment)
        if shift is None:
            return result
        self.get_logger().info(f'Can offset from taught grasp: x={shift[0]:+.3f}, '
                               f'y={shift[1]:+.3f} m; correcting once')
        start = self._map_pose()
        destination = compose(start, shift)
        self._require_pose(destination, self.pickup, .20, .26)
        self._move_marker_arm(self.home_pose, operation_id, 'HOME')
        if not self._drive_to_waypoint(operation_id, start, destination, carrying=False,
                                       alignment=True):
            # The navigation action has already handled cancellation or failure.
            raise OperationCancelled()
        self.aligned_pickup = self._map_pose()
        self._set_state(TaskState.MOVE_TO_RECOGNITION, operation_id)
        self._move_marker_arm(self.recognition_pose, operation_id, 'RECOGNITION')
        self._sleep_cancelable(self.recognition_settle, operation_id)
        self._set_state(TaskState.VISION_SEARCH, operation_id)
        result = super()._find_object(operation_id)
        if object_shift((result.x, result.y, result.z), taught, *self.coke_alignment):
            raise RuntimeError('Can still outside taught grasp tolerance after correction')
        return result

    def _profile_pick_targets(self, point, operation_id):
        targets = super()._profile_pick_targets(point, operation_id)
        if not self.b_marker_pick or self.current_target_class != 'coke' or targets is None:
            return targets
        with self._lock:
            self._ensure_active(operation_id)
            now = time.monotonic()
            if (self.driving or self._manual_drive_enabled or self.stopped_since is None
                    or now - self.odom_at > .5 or now - self.stopped_since < .3):
                raise RuntimeError('B reach preview requires a parked base and fresh odometry')
        while True:
            try:
                return self._preview_coke_approach(*targets, operation_id)
            except RuntimeError as exc:
                if not self.voice_roundtrip or str(exc) != 'No tested high approach produced a plan to the can':
                    raise
                self.get_logger().warn('No reach plan; observing the parked can again')
                self._sleep_cancelable(1., operation_id)
                observed = self._find_object(operation_id)
                targets = super()._profile_pick_targets((observed.x, observed.y, observed.z), operation_id)

    def _on_cargo_ready(self, operation_id):
        if (self.auto_pickup_b or self.b_marker_pick) and not self.auto_delivery:
            with self._lock:
                self._ensure_active(operation_id)
                self._set_state(TaskState.DRIVE_TO_PLACE, operation_id)
                self._set_manual_drive(False, force=True)
            self.get_logger().info(f'Pickup {self.marker_pick_site.upper()} complete; holding at CARGO with base locked')
            return
        if not self.auto_delivery:
            return super()._on_cargo_ready(operation_id)
        origin = self.aligned_pickup or self.pickup
        departure = {'turn_before_departure': True}
        if self.b_marker_pick:
            try:
                self._set_route_footprint(operation_id, carrying=True)
                self._set_state(TaskState.DRIVE_TO_DELIVERY, operation_id)
                origin = self._back_away_from_pickup(operation_id, origin)
                if self.stop_after_backup:
                    with self._lock:
                        self._ensure_active(operation_id)
                        self._lock_navigation()
                        self._set_manual_drive(False, force=True)
                        self._set_state(TaskState.DRIVE_TO_PLACE, operation_id)
                    self.get_logger().info('후진 시험 완료. 바퀴 잠금, CARGO 유지. 회수 준비 후 B.')
                    return
                departure = {'behavior_tree': str(Path(self.tree).with_name('observation_transit.xml'))}
            except OperationCancelled:
                raise
            except Exception as exc:
                self._lock_navigation()
                self._fail_operation(operation_id, f'CARGO departure failed: {exc}', auto_home=False)
                return
        if self._drive_to_waypoint(operation_id, origin, self.delivery, carrying=True, **departure):
            with self._lock:
                self._set_state(TaskState.DRIVE_TO_PLACE, operation_id)
            self.get_logger().info('Delivery reached and stopped; waiting for open palm or B')

    def palm_callback(self, msg):
        if not self.stop_after_backup:
            super().palm_callback(msg)

    def _after_release_home(self, operation_id):
        if self.stop_after_backup:
            self._set_route_footprint(operation_id, carrying=False)
            super()._after_release_home(operation_id)
            return
        departure = {'turn_before_departure': True}
        if self.auto_delivery and self.b_marker_pick:
            self._set_route_footprint(operation_id, carrying=False)
            return_tree = 'waiting_return.xml' if self.supervised_a_roundtrip else 'observation_transit.xml'
            departure = {'behavior_tree': str(Path(self.tree).with_name(return_tree)),
                         'position_only': self.supervised_a_roundtrip}
        if self.auto_delivery and not self._drive_to_waypoint(
                operation_id, self.delivery, self.waiting, carrying=False,
                waypoint_label='waiting', **departure):
            return
        super()._after_release_home(operation_id)

    def _back_away_from_pickup(self, op, origin):
        """Reverse 12 cm under the loaded footprint before planning the delivery turn."""
        from marker_parking_trial import relative_pose

        parked = self._check_parked_drive(op)
        self._require_pose(parked, origin, .12, .20)
        start = self._parking_odom()
        attempts = 0
        while True:
            self._ensure_active(op)
            dx, dy, angle = relative_pose(start, self._parking_odom())
            if not -.145 <= dx <= .01 or abs(dy) > .025 or abs(angle) > .10:
                raise RuntimeError('Loaded backup left the straight reverse corridor')
            remaining = .12 + dx
            if remaining <= .01:
                self.get_logger().info(f'CARGO backup stopped: reverse={-dx:.3f} m')
                return self._check_parked_drive(op)
            if attempts >= 5:
                raise RuntimeError('Loaded backup did not reach its departure point')
            try:
                self._parking_motion(op, 'back_up', min(.12, remaining), continuous=True)
            except ParkingReplan:
                if self.voice_roundtrip:
                    continue
            attempts += 1

    def _set_route_footprint(self, operation_id, carrying):
        """Update both Nav2 maps at rest before leaving with the can or empty gripper."""
        from rcl_interfaces.srv import SetParametersAtomically
        from rclpy.parameter import Parameter

        # CARGO points to the robot's right. Include the can below the pads and
        # camera as well as the existing base envelope, in metres in base_link.
        polygon = ('[[0.15,0.28],[-0.28,0.28],[-0.28,-0.36],[0.15,-0.36]]'
                   if carrying else self.get_parameter('home_nav_footprint').value)
        self._lock_navigation()
        for name in ('local_costmap', 'global_costmap'):
            self._ensure_active(operation_id)
            if self.stopped_since is None or self.driving or self._manual_drive_enabled:
                raise RuntimeError('Changing the footprint requires a parked base')
            service = f'/{name}/{name}/set_parameters_atomically'
            client = self.create_client(SetParametersAtomically, service, callback_group=self.callback_group)
            try:
                if not client.wait_for_service(timeout_sec=2.):
                    raise RuntimeError(f'{service} unavailable')
                param = Parameter('footprint', value=polygon).to_parameter_msg()
                reply = self._wait_future(client.call_async(
                    SetParametersAtomically.Request(parameters=[param])), operation_id, service, 4.)
                if not reply.result.successful:
                    raise RuntimeError(f'{service}: {reply.result.reason}')
            finally:
                self.destroy_client(client)
        self.get_logger().info(f'Nav2 parking footprint updated on both maps: {polygon}')

    def _align_base(self, operation_id, start, destination):
        """Rotate, advance straight, then restore the taught heading with collision checks."""
        def face(yaw):
            actual = self._check_drive()
            turn = math.remainder(yaw - actual[2], math.tau)
            if abs(turn) <= .04:
                return
            self._wait_for_server(self.spinner, 'alignment Spin', operation_id)
            goal = Spin.Goal()
            goal.target_yaw = turn
            goal.time_allowance.sec = 40
            self._execute_base_action(self.spinner, goal, operation_id, 'alignment turn', 42.,
                                      alignment_origin=start)
            self._require_pose(self._check_drive(), (*actual[:2], yaw), .025, .07)

        if math.dist(start[:2], destination[:2]) > .02:
            face(math.atan2(destination[1] - start[1], destination[0] - start[0]))
            current = self._check_drive()
            dx, dy = destination[0] - current[0], destination[1] - current[1]
            forward = dx * math.cos(current[2]) + dy * math.sin(current[2])
            lateral = -dx * math.sin(current[2]) + dy * math.cos(current[2])
            if abs(lateral) > .02 or not -.02 <= forward <= .16:
                raise RuntimeError('Straight alignment segment outside local corridor')
            if forward > .01:
                self._wait_for_server(self.advance, 'alignment DriveOnHeading', operation_id)
                goal = DriveOnHeading.Goal()
                goal.target.x = forward
                goal.speed = .045
                goal.time_allowance.sec = 12
                self._execute_base_action(self.advance, goal, operation_id, 'alignment advance',
                                          14., alignment_origin=start)
        face(destination[2])

    def _drive_to_waypoint(self, operation_id, origin, destination, *, carrying, alignment=False,
                           waypoint_label=None, behavior_tree=None, position_only=False,
                           turn_before_departure=False, optional_staging=False):
        """Move with the base mux and require stationary odometry before handing off."""
        state = TaskState.DRIVE_TO_DELIVERY if carrying else TaskState.DRIVE_TO_PICKUP
        label = waypoint_label or ('delivery' if carrying else 'pickup')
        if waypoint_label == 'waiting':
            state = TaskState.DRIVE_TO_WAITING
        if alignment:
            state, label = TaskState.ALIGN_PICKUP, 'marker correction'
        try:
            with self._lock:
                self._set_state(state, operation_id)
            if not alignment:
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
            goal.behavior_tree = behavior_tree or self.tree
            parked = self._wait_transit_pose(operation_id) if self.voice_roundtrip else None
            with self._lock:
                self._ensure_active(operation_id)
                start = parked or self._check_drive()
                if origin is not None:
                    self._require_pose(start, origin, .04 if alignment else (.12 if carrying else .20),
                                       .08 if alignment else (.20 if carrying else .26))
                if (self.stopped_since is None
                        or time.monotonic() - self.stopped_since < 0.3):
                    raise RuntimeError('Robot must be stationary before navigation')
            if turn_before_departure:
                self._turn_for_departure(operation_id, goal.pose, start, label)
                goal.pose.header.stamp = self.get_clock().now().to_msg()
            if self.voice_roundtrip and not alignment:
                short_leg = optional_staging or (position_only and waypoint_label != 'waiting')
                actual = self._navigate_roundtrip(operation_id, goal, label,
                                                  45. if short_leg else 180., destination,
                                                  math.pi if position_only else .18,
                                                  optional_staging=optional_staging)
                self._report_waypoint_stop(label, actual, destination)
                return True
            if alignment:
                self._align_base(operation_id, start, destination)
            else:
                timeout = 45.0 if position_only else 180.0
                self._execute_base_action(self.navigator, goal, operation_id, label, timeout)
            actual = self._map_pose()
            heading_tolerance = .07 if alignment else (math.pi if position_only else .18)
            self._require_pose(actual, destination, .035 if alignment else .10, heading_tolerance)
            self._report_waypoint_stop(f'{label} approach' if position_only else label,
                                       actual, destination)
            return True
        except OperationCancelled:
            return False
        except StagingUnavailable:
            raise
        except Exception as exc:
            self._lock_navigation()
            self._fail_operation(operation_id, f'Nav2 {label} failed: {exc}', auto_home=False)
            return False
        finally:
            self._lock_navigation()
            with self._lock:
                self.alignment_origin = None

    def _wait_transit_pose(self, op, *, reference=None):
        """Require new, consistent transforms and stopped odometry with wheels locked."""
        started = time.monotonic()
        first = None
        next_log = started + 3.
        while True:
            with self._lock:
                self._ensure_active(op)
                if self.driving or self._manual_drive_enabled:
                    raise RuntimeError('Waiting for feedback requires locked wheels')
                try:
                    pose = self._check_drive()
                    if (self.stopped_since is None
                            or self.odom_at - max(started, self.stopped_since) < .3):
                        raise FeedbackPending('Waiting for stationary wheel feedback')
                    if reference and (math.dist(reference[:2], pose[:2]) > .20 or
                                      abs(math.remainder(pose[2]-reference[2], math.tau)) > .45):
                        raise FeedbackPending('Map pose changed across the pause')
                    stamp = self._map_stamp
                    if first and stamp > first[0] and time.monotonic() - first[1] >= .3:
                        if (math.dist(pose[:2], first[2][:2]) <= .035 and
                                abs(math.remainder(pose[2]-first[2][2], math.tau)) <= .08):
                            return pose
                        first = None
                    if first is None:
                        first = (stamp, time.monotonic(), pose)
                except FeedbackPending as exc:
                    first = None
                    if time.monotonic() >= next_log:
                        self.get_logger().warn(f'Wheels locked: {exc}')
                        next_log = time.monotonic() + 10.
            self._sleep_cancelable(.10, op)

    def _navigate_roundtrip(self, op, goal, label, timeout, destination, yaw_tolerance, *,
                            optional_staging=False):
        """Replan an absolute waypoint only after the previous action is terminal."""
        prior = None
        self._awaiting_transit = True
        try:
            while True:
                pose = self._wait_transit_pose(op, reference=prior)
                goal.pose.header.stamp = self.get_clock().now().to_msg()
                handle = self._send_goal(self.navigator, goal, op, f'Nav2 {label}')
                with self._lock:
                    self._ensure_active(op)
                    self._transit_handle = handle
                    self._transit_last_pose = pose
                    self._transit_deadline = time.monotonic() + timeout
                    self._transit_pause = None
                    try:
                        self._check_drive()
                    except FeedbackPending as exc:
                        self._transit_pause = str(exc)
                        handle.cancel_goal_async()
                    else:
                        self.driving = True
                result = self._wait_result(handle, op, f'Nav2 {label}', timeout=timeout+10.)
                with self._lock:
                    self._ensure_active(op)
                    self._lock_navigation()
                    prior = self._transit_last_pose
                    paused = self._transit_pause
                    self._transit_handle = None
                if result.status == GoalStatus.STATUS_SUCCEEDED:
                    actual = self._wait_transit_pose(op, reference=prior)
                    if (math.dist(actual[:2], destination[:2]) <= .10 and
                            abs(math.remainder(actual[2]-destination[2], math.tau)) <= yaw_tolerance):
                        return actual
                    paused = 'outside arrival tolerance'
                elif not (result.status == GoalStatus.STATUS_ABORTED or
                          (paused and result.status == GoalStatus.STATUS_CANCELED)):
                    raise RuntimeError(f'Unexpected {label} result {result.status}')
                if optional_staging and paused in (None, 'Navigation leg timed out', 'outside arrival tolerance'):
                    raise StagingUnavailable(label)
                self.get_logger().warn(f'Replanning {label} after verified stop: {paused or "Nav2 aborted"}')
                self._sleep_cancelable(1., op)
        finally:
            with self._lock:
                self._lock_navigation()
                self._transit_handle = None
                self._transit_pause = None
                self._awaiting_transit = False

    def _turn_for_departure(self, operation_id, destination, start, label):
        """Keep navigation locked while planning, then execute a collision-checked spin."""
        self._wait_for_server(self.path_planner, 'Nav2 planner', operation_id)
        plan = ComputePathToPose.Goal()
        plan.goal = destination
        plan.planner_id = 'GridBased'
        plan.use_start = False
        handle = self._send_goal(self.path_planner, plan, operation_id, 'departure plan')
        result = self._wait_result(handle, operation_id, 'departure plan', timeout=10.)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Departure plan returned status {result.status}')
        path = result.result.path
        if path.header.frame_id != 'map':
            raise RuntimeError('Departure path must use the map frame')
        actual = self._check_drive()
        self._require_pose(actual, start, .05, .18)
        heading = departure_heading(((p.pose.position.x, p.pose.position.y) for p in path.poses),
                                    actual[:2])
        turn = math.remainder(heading - actual[2], math.tau)
        self.get_logger().info(f'Departure to {label}: turn={math.degrees(turn):+.1f} deg')
        if abs(turn) > .15:
            self._wait_for_server(self.spinner, 'Nav2 Spin', operation_id)
            spin = Spin.Goal()
            spin.target_yaw = turn
            spin.time_allowance.sec = 24
            self._execute_base_action(self.spinner, spin, operation_id, f'departure to {label}',
                                      26.)
        self._ensure_active(operation_id)
        actual = self._check_drive()
        self._require_pose(actual, (*start[:2], heading), .05, .18)
        self.get_logger().info(f'Departure to {label}: heading verified')

    def _execute_base_action(self, client, goal, operation_id, label, timeout,
                             alignment_origin=None, parking=False, straight_leg=None):
        recover_relative = self.voice_roundtrip and parking
        handle = self._send_goal(client, goal, operation_id, f'Nav2 {label}')
        try:
            with self._lock:
                self._ensure_active(operation_id)
                if recover_relative:
                    self._awaiting_transit = True
                    self._transit_handle = handle
                    self._transit_deadline = time.monotonic() + timeout - 2.
                    self._transit_pause = None
                try:
                    self._check_drive()
                    if straight_leg is not None:
                        self._check_straight_segment(*straight_leg)
                except FeedbackPending as exc:
                    if not recover_relative:
                        raise
                    self._transit_pause = str(exc)
                    handle.cancel_goal_async()
                else:
                    self.alignment_origin = alignment_origin
                    self._straight_leg = straight_leg
                    if parking:
                        self._parking_goal = handle
                    self.driving = True
            result = self._wait_result(handle, operation_id, f'Nav2 {label}', timeout=timeout)
            with self._lock:
                self._ensure_active(operation_id)
                self._lock_navigation()
                paused_at = self._depth_pause_at if parking else None
            if recover_relative and (result.status == GoalStatus.STATUS_ABORTED or
                                     (self._transit_pause and result.status in (
                                         GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED))):
                self._wait_transit_pose(operation_id)
                self.get_logger().warn(f'{label}: recomputing remaining distance from stopped odometry')
                raise ParkingReplan()
            if paused_at is not None:
                if result.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_SUCCEEDED):
                    raise RuntimeError(f'Interrupted parking goal ended with status {result.status}')
                self._confirm_depth_recovery(operation_id, paused_at)
                raise ParkingReplan()
        finally:
            with self._lock:
                self._lock_navigation()
                if straight_leg is not None:
                    self.alignment_origin = None
                    self._straight_leg = None
                if recover_relative:
                    self._awaiting_transit = False
                    self._transit_handle = None
                    self._transit_pause = None
                if parking and self._parking_goal is handle:
                    self._parking_goal = None
                    self._depth_pause_at = None
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Nav2 {label} returned status {result.status}')
        if recover_relative:
            self._wait_transit_pose(operation_id)
            return
        completed_at = time.monotonic()
        deadline = completed_at + 3.0
        first_stopped_sample = None
        while True:
            self._ensure_active(operation_id)
            now = time.monotonic()
            with self._lock:
                if (self.odom_at > completed_at and now - self.odom_at < 0.5
                        and self.stopped_since is not None):
                    if first_stopped_sample is None:
                        first_stopped_sample = self.odom_at
                    if self.odom_at - max(first_stopped_sample, self.stopped_since) >= 0.3:
                        return
                else:
                    first_stopped_sample = None
            if now >= deadline:
                raise RuntimeError(f'Could not confirm stationary wheels after {label}')
            self._sleep_cancelable(0.05, operation_id)

    def _confirm_depth_recovery(self, operation_id, paused_at):
        """Require stopped wheels and two distinct new clouds before allowing a replan."""
        first_cloud = None
        while time.monotonic() < paused_at + DEPTH_RECOVERY_SEC:
            with self._lock:
                self._ensure_active(operation_id)
                if self.driving or self._manual_drive_enabled:
                    raise RuntimeError('Depth recovery requires locked wheels')
                try:
                    self._check_drive(max_depth_age=.35)
                except ParkingDepthStale:
                    first_cloud = None
                else:
                    stamp = self.dock_depth.received
                    if (self.stopped_since is not None
                            and self.odom_at - max(paused_at, self.stopped_since) >= .3
                            and stamp > paused_at):
                        if first_cloud is not None and stamp > first_cloud:
                            return
                        first_cloud = stamp
                    else:
                        first_cloud = None
            self._sleep_cancelable(.05, operation_id)
        raise RuntimeError('Could not confirm stopped wheels and fresh depth within 2 seconds')

    def _report_waypoint_stop(self, label, actual, target):
        heading_error = math.degrees(math.remainder(actual[2] - target[2], 2 * math.pi))
        dx, dy = actual[0] - target[0], actual[1] - target[1]
        forward = dx * math.cos(target[2]) + dy * math.sin(target[2])
        left = -dx * math.sin(target[2]) + dy * math.cos(target[2])
        self.get_logger().info(
            f'Nav2 {label} stopped: x={actual[0]:.4f}, y={actual[1]:.4f}, '
            f'yaw={actual[2]:.4f}; error={math.dist(actual[:2], target[:2]):.4f} m, '
            f'heading_error={heading_error:+.2f} deg; forward={forward:+.3f}, left={left:+.3f} m')


def main():
    """Run with independent callbacks for feedback, stop and action results."""
    rclpy.init()
    node = PickupControl()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    depth_executor = None
    if node.dock_depth is not None:
        depth_executor = SingleThreadedExecutor(context=node.context)
        depth_executor.add_node(node.dock_depth.node)

        def spin_depth():
            try:
                depth_executor.spin()
            except ExternalShutdownException:
                pass

        depth_thread = Thread(target=spin_depth, name='dock-depth')
        depth_thread.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if depth_executor is not None:
            depth_executor.shutdown()
            depth_thread.join()
            node.dock_depth.node.destroy_node()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
