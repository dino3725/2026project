"""Run one staged AirPods trial using the saved, reviewed joint trajectories."""

import argparse
from collections import deque
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import sys
from time import monotonic
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import GetMotionPlan
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from rosidl_runtime_py.set_message import set_message_fields
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String
from std_srvs.srv import Trigger

from airpod_alignment import high_approach_position_ready, lateral_joint_goal
from airpod_alignment import planned_endpoint_matches_target
from analyze_arm_tracking import next_tracking_target
from control_pkg.control_node import OperationCancelled
from control_pkg.task_state import TaskState
from measurement_control import MeasurementControl
from plan_airpod_top_down import state
from pose_diagnostics import ArmChain
from screen_airpod_trial import screen


ROOT = Path(__file__).resolve().parents[2]
LEGS = ('approach', 'descent', 'lift')


def verified_bytes(path, digest):
    """Load an artifact only if it matches the previously reviewed bytes."""
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != digest:
        raise ValueError(f'Reviewed file changed: {path.name}')
    return data


def load_review(directory, approach_only=False):
    """Read back the fixed three-leg plan and its matching geometry review."""
    manifest = json.loads((directory / 'airpod_trial_manifest.json').read_text())
    raw = json.loads(verified_bytes(
        directory / 'airpod_read_only_plan.json', manifest['plan_sha256']))
    geometry = json.loads(verified_bytes(
        directory / 'airpod_saved_plan_geometry.json', manifest['geometry_sha256']))
    xml = verified_bytes(ROOT / 'log/measured_model_20261111/measured.urdf',
                         manifest['model_sha256']).decode()
    trajectories = {}
    for name in LEGS[:1] if approach_only else LEGS:
        bounds = geometry[name]
        gaps = [bounds['min_scanned_mm'][key] for key in ('support', 'case')]
        interpolation = bounds['max_robot_motion_between_samples_bound_mm']
        clearance = min(gaps) - interpolation
        minimum = 40. if approach_only else 0.
        if (not np.isfinite([*gaps, interpolation]).all()
                or clearance <= minimum or raw[name]['code'] != MoveItErrorCodes.SUCCESS):
            raise ValueError(f'{name}: path or clearance review failed')
        if name != 'approach' and (raw[name]['fraction'] != 1.
                                   or not raw[name]['line_review']['within_screening_limits']):
            raise ValueError(f'{name}: incomplete Cartesian or line review')
        trajectory = raw[name]['trajectory']
        if trajectory['joint_names'] != list(MeasurementControl.JOINT_NAMES):
            raise ValueError(f'{name}: unexpected arm joints')
        points = trajectory['points']
        fields = [np.asarray([p[k] for p in points], dtype=float)
                  for k in ('positions', 'velocities', 'accelerations')]
        times = np.asarray([p['time_from_start']['sec'] + p['time_from_start']['nanosec'] / 1e9
                            for p in points])
        if (len(points) < 2 or any(
                a.shape != (len(points), 4) or not np.isfinite(a).all() for a in fields)
                or times[0] != 0. or not np.all(np.diff(times) > 0)
                or not 0 < times[-1] <= 20
                or np.max(np.abs(fields[1])) > .480001
                or np.max(np.abs(fields[2])) > 1.03):
            raise ValueError(f'{name}: invalid trajectory timing or dynamics')
        trajectories[name] = trajectory
    return raw['targets_m'], trajectories, ET.canonicalize(xml, strip_text=True)


class AirPodsTrial(MeasurementControl):
    """Leave driving disabled and hold between the three operator requests."""

    def __init__(self, directory, one_shot=False, correct_approach=False,
                 approach_only=False):
        self.targets, self.trajectories, self.model = load_review(
            directory, approach_only=approach_only)
        self.legs = LEGS[:1] if approach_only else LEGS
        self.model_confirmed = False
        self.model_conflict = False
        self.phase = 0
        self.home_attempted = False
        self.gripper_feedback = None
        self.arm_history = deque(maxlen=400)
        self.correct_approach = correct_approach
        self.lateral_attempted = False
        self.approach_reference = None
        super().__init__()
        if correct_approach:
            self.arm_chain = ArmChain(self.model)
            self.plan_client = self.create_client(
                GetMotionPlan, '/plan_kinematic_path', callback_group=self.callback_group)
        self.create_subscription(
            String, '/robot_description', self.check_model,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if one_shot:
            self.create_timer(.25, self.start_one_shot, callback_group=self.callback_group)
            self.get_logger().info('AIRPODS TRIAL: one shot requested, waiting for feedback')
        else:
            self.create_service(Trigger, '/airpod_trial/home', self.request_home,
                                callback_group=self.callback_group)
            for phase, name in enumerate(('approach', 'descend', 'grasp_lift')[:len(self.legs)]):
                self.create_service(Trigger, f'/airpod_trial/{name}',
                                    self.callback_for(phase), callback_group=self.callback_group)
            if approach_only and correct_approach:
                self.create_service(Trigger, '/airpod_trial/align_right_5mm',
                                    self.request_align_right,
                                    callback_group=self.callback_group)
            self.get_logger().info('AIRPODS TRIAL: waiting for explicit staged service requests')

    def joint_state_callback(self, msg):
        """Record actual finger joints, including after the action result."""
        super().joint_state_callback(msg)
        joints = dict(zip(msg.name, msg.position))
        values = (joints.get('gripper_left_joint'), joints.get('gripper_right_joint'))
        angles = [joints.get(name) for name in self.JOINT_NAMES]
        if None not in angles and np.isfinite(angles).all():
            with self._lock:
                self.arm_history.append((monotonic(), angles))
        if None not in values and np.isfinite(values).all():
            with self._lock:
                self.gripper_feedback = monotonic(), values

    def verify_open(self, operation, started):
        """Wait for both fingers to reach the opening used by the plan."""
        deadline = monotonic() + 3.
        while monotonic() < deadline:
            self._ensure_active(operation)
            with self._lock:
                feedback = self.gripper_feedback
            if feedback:
                stamp, positions = feedback
                if stamp >= started and monotonic() - stamp <= .5 and all(
                        abs(value - self.gripper_open) <= .001 for value in positions):
                    self.get_logger().info(f'AIRPOD measured opening verified: {positions}')
                    return
            self._sleep_cancelable(.05, operation)
        raise RuntimeError('Finger opening did not settle at the reviewed value')

    def start_one_shot(self):
        """Start only once, after the model, joystick and joint data are ready."""
        with self._lock:
            if (self.home_attempted or self._stop_event.is_set()
                    or not self.model_confirmed or self.blocked_reason()):
                return
            if 'total_control_node' not in self.get_node_names():
                return
            self.home_attempted = True
            self._preparing = True
            self._start_operation(self.run_one_shot)

    def run_one_shot(self, operation):
        """Run the same guarded stages without requiring individual service calls."""
        self.prepare_home(operation, keep_busy=True)
        for phase in range(len(self.legs)):
            if self._stop_event.is_set() or self.phase != phase:
                break
            self.run_stage(phase, operation, keep_busy=True)
        with self._lock:
            self._preparing = False

    def prepare(self, request, response):
        """Disable unrelated measurement movements during the reviewed trial."""
        response.message = 'Use the AirPods trial services'
        return response

    def check_model(self, msg):
        """Require the active model to match the reviewed calibration."""
        try:
            matches = ET.canonicalize(msg.data, strip_text=True) == self.model
        except ET.ParseError:
            matches = False
        with self._lock:
            self.model_conflict = self.model_conflict or not matches
            self.model_confirmed = matches and not self.model_conflict

    def check_start(self, name):
        """Reject a planned move if the robot drifted from its reviewed start."""
        actual = np.asarray(self._current_joint_positions, dtype=float)
        expected = self.trajectories[name]['points'][0]['positions']
        if actual.shape != (4,) or not np.isfinite(actual).all():
            raise ValueError(f'{name}: actual arm joints are unavailable')
        error = float(np.rad2deg(np.max(np.abs(actual - expected))))
        if error > 2.:
            hint = '; call /airpod_trial/home first' if name == 'approach' else ''
            raise ValueError(f'{name}: start joint error {error:.1f} degrees exceeds 2{hint}')

    def request_home(self, request, response):
        """Move to the existing HOME pose before the first reviewed approach."""
        with self._lock:
            reason = self.blocked_reason()
            if not self.model_confirmed:
                reason = 'Active calibrated arm model not confirmed'
            if self.phase != 0 or self._preparing or self._stop_event.is_set():
                reason = 'Wrong stage, busy, or stopped'
            if self.home_attempted:
                reason = 'HOME preparation was already requested'
            response.success = not reason
            if reason:
                response.message = reason
                self.get_logger().warn(f'AIRPOD home rejected: {reason}')
                return response
            self.home_attempted = True
            self._preparing = True
            self._start_operation(self.prepare_home)
            response.message = 'HOME accepted; wait for AIRPOD home complete in control.log'
            return response

    def prepare_home(self, operation, keep_busy=False):
        """Check feedback against the saved approach trajectory after HOME."""
        try:
            self._set_state(TaskState.RETURN_HOME, operation)
            self._send_joint_pose(self.home_pose, operation, 'AIRPOD HOME')
            with self._lock:
                self._ensure_active(operation)
                self.check_start('approach')
                self._set_state(TaskState.IDLE, operation)
            self.get_logger().info('AIRPOD home complete; approach start matched')
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(operation, f'AIRPOD home: {exc}', auto_home=False)
            with self._lock:
                self._stop_event.set()
        finally:
            with self._lock:
                self._preparing = keep_busy

    def callback_for(self, phase):
        """Accept each operation once and only after the preceding move succeeded."""
        def callback(request, response):
            with self._lock:
                reason = self.blocked_reason()
                if not self.model_confirmed:
                    reason = 'Active calibrated arm model not confirmed'
                if self.phase != phase or self._preparing or self._stop_event.is_set():
                    reason = 'Wrong stage, busy, or stopped'
                if not reason:
                    try:
                        self.check_start(LEGS[phase])
                    except ValueError as exc:
                        reason = str(exc)
                response.success = not reason
                if reason:
                    response.message = reason
                    self.get_logger().warn(f'AIRPOD {LEGS[phase]} rejected: {reason}')
                    return response
                self._preparing = True
                self._start_operation(lambda operation: self.run_stage(phase, operation))
                response.message = f'Accepted {LEGS[phase]}; wait for completion in control.log'
                return response

        return callback

    def run_stage(self, phase, operation, keep_busy=False):
        """Open, descend, or close and lift, using cancellable action goals."""
        leg = self.legs[phase]
        try:
            self._set_state(TaskState.PICKING, operation)
            if phase == 0:
                started = monotonic()
                self._send_gripper(self.gripper_open, operation, 'AIRPOD OPEN')
                self.verify_open(operation, started)
            elif phase == 1:
                self.verify_open(operation, monotonic())
            elif phase == 2:
                self._send_gripper(self.gripper_closed, operation, 'AIRPOD CLOSE',
                                   accept_stall=True)
            self._ensure_active(operation)
            with self._lock:
                self.check_start(leg)
            target = self.targets['pick' if leg == 'descent' else leg]
            self.execute_reviewed(self.trajectories[leg], operation, leg, target)
            if phase == 0 and self.correct_approach:
                self.refine_approach(operation)
            measured = self.tf_buffer.lookup_transform(self.base_frame, self.end_effector_link,
                                                       Time()).transform.translation
            actual = np.array([measured.x, measured.y, measured.z])
            error = float(np.linalg.norm(actual - target))
            self.get_logger().info(
                f'AIRPOD {leg} tool position={actual.tolist()}; error={error * 1000:.1f} mm')
            if phase < 2 and (not np.isfinite(error) or error > .006):
                raise RuntimeError(f'{leg}: tool feedback differs from review by over 6 mm')
            with self._lock:
                self._ensure_active(operation)
                self.phase += 1
            self.get_logger().info(f'AIRPOD {leg} complete; holding position')
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(operation, f'AIRPOD {leg}: {exc}', auto_home=False)
            with self._lock:
                self._stop_event.set()
        finally:
            with self._lock:
                self._preparing = keep_busy

    def execute_reviewed(self, trajectory, operation, label, target=None):
        """Execute an already screened trajectory through the cancellable action."""
        self._wait_for_server(self.execute_trajectory_client, 'MoveIt execution', operation)
        goal = ExecuteTrajectory.Goal()
        set_message_fields(goal.trajectory.joint_trajectory, deepcopy(trajectory))
        handle = self._send_goal(self.execute_trajectory_client, goal, operation, label)
        result = self._wait_result(handle, operation, label, self.result_timeout)
        if (result.status != GoalStatus.STATUS_SUCCEEDED
                or result.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'execution failed: {result.result.error_code.val}')
        self._verify_trajectory_arrival(goal.trajectory.joint_trajectory, operation, label, target)

    def request_align_right(self, request, response):
        """Accept one small lateral correction after a completed high approach."""
        with self._lock:
            reason = self.blocked_reason()
            if (self.phase != 1 or self.lateral_attempted or self._preparing
                    or self._stop_event.is_set()):
                reason = 'High approach incomplete, busy, or already aligned'
            response.success = not reason
            if reason:
                response.message = reason
                return response
            self.lateral_attempted = self._preparing = True
            self._start_operation(self.align_right)
            response.message = '5 mm right alignment accepted; wait for feedback'
            return response

    def align_right(self, operation):
        """Replan from current feedback and require a measured rightward move."""
        try:
            self._ensure_active(operation)
            before = self.tf_buffer.lookup_transform(
                self.base_frame, self.end_effector_link, Time()).transform.translation
            with self._lock:
                reference = self.approach_reference
            if reference is None:
                raise RuntimeError('Last commanded approach reference is unavailable')
            target = lateral_joint_goal(reference, before.x, before.y, -.005)
            trajectory = self.plan_correction(target, operation)
            self.execute_reviewed(trajectory, operation, 'AIRPOD right alignment')
            self._sleep_cancelable(1., operation)
            after = self.tf_buffer.lookup_transform(
                self.base_frame, self.end_effector_link, Time()).transform.translation
            change = np.array([after.x - before.x, after.y - before.y,
                               after.z - before.z])
            self.get_logger().info(
                f'AIRPOD right alignment observed delta={change.tolist()} m')
            if (not .003 <= -change[1] <= .008 or abs(change[0]) > .004
                    or abs(change[2]) > .004):
                raise RuntimeError('Right alignment did not match the intended shift')
            self.get_logger().info('AIRPOD right alignment complete; holding position')
        except OperationCancelled:
            return
        except Exception as exc:
            self._fail_operation(operation, f'AIRPOD right alignment: {exc}',
                                 auto_home=False)
            with self._lock:
                self._stop_event.set()
        finally:
            with self._lock:
                self._preparing = False

    def refine_approach(self, operation):
        """Reuse the bounded feedback rule at the reviewed approach height."""
        nominal = self.trajectories['approach']['points'][-1]['positions']
        commanded, previous = nominal, None
        for attempt in range(4):
            self._sleep_cancelable(4., operation)
            self._ensure_active(operation)
            with self._lock:
                now = monotonic()
                window = [(t, q) for t, q in self.arm_history if now - t <= .8]
            samples = ([q for _, q in window] if window and now - window[-1][0] <= .2
                       and window[-1][0] - window[0][0] >= .4 else [])
            result = next_tracking_target(nominal, commanded, samples, self.arm_chain, previous)
            self.get_logger().info(f'AIRPOD approach feedback {attempt}: {result}')
            if len(self.legs) == 1 and high_approach_position_ready(result):
                with self._lock:
                    self.approach_reference = list(commanded)
                self.get_logger().info(
                    'AIRPOD high approach met 5 mm model position budget; '
                    'remaining joint residual recorded without another move')
                return
            if result['reason'] == 'within_tolerance':
                with self._lock:
                    self.approach_reference = list(commanded)
                return
            if attempt == 3 or result['target'] is None:
                raise RuntimeError(f'Approach feedback did not meet threshold: {result["reason"]}')
            commanded = result['target']
            trajectory = self.plan_correction(commanded, operation)
            self.execute_reviewed(trajectory, operation, f'approach correction {attempt + 1}')
            previous = result

    def plan_correction(self, positions, operation):
        """Screen each new correction against the observed case and support."""
        deadline = monotonic() + 5.
        while not self.plan_client.service_is_ready():
            if monotonic() >= deadline:
                raise RuntimeError('MoveIt planning service is unavailable')
            self._sleep_cancelable(.1, operation)
        with self._lock:
            actual = list(self._current_joint_positions)
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = self.move_group_name
        motion.start_state = state(self.JOINT_NAMES, actual)
        motion.allowed_planning_time = self.moveit_planning_time
        motion.num_planning_attempts = 3
        motion.max_velocity_scaling_factor = self.moveit_velocity_scale
        motion.max_acceleration_scaling_factor = self.moveit_acceleration_scale
        motion.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=angle, tolerance_above=.001,
                            tolerance_below=.001, weight=1.)
            for name, angle in zip(self.JOINT_NAMES, positions)])]
        response = self._wait_future(self.plan_client.call_async(request), operation,
                                     'approach correction plan', 12.).motion_plan_response
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'Approach correction planning failed: {response.error_code.val}')
        trajectory = message_to_ordereddict(response.trajectory.joint_trajectory)
        if trajectory['joint_names'] != self.JOINT_NAMES:
            raise RuntimeError('Unexpected joint order in approach correction')
        if not trajectory['points'] or not planned_endpoint_matches_target(
                trajectory['points'][-1]['positions'], positions):
            raise RuntimeError('Approach correction endpoint differs from requested joints')
        result = screen(trajectory, 'approach', self.targets)
        clearance = (min(result['min_scanned_mm'].values())
                     - result['max_robot_motion_between_samples_bound_mm'])
        self.get_logger().info(f'AIRPOD approach correction screened clearance={clearance:.1f} mm')
        minimum = 40. if len(self.legs) == 1 else 18.
        if not np.isfinite(clearance) or clearance < minimum:
            raise RuntimeError(
                f'Approach correction has less than {minimum:g} mm of screened clearance')
        self._ensure_active(operation)
        with self._lock:
            current = list(self._current_joint_positions)
        if np.max(abs(np.array(current) - trajectory['points'][0]['positions'])) > np.deg2rad(.5):
            raise RuntimeError('Approach correction start no longer matches measured joints')
        return trajectory


def main():
    """Launch a supervisor or its single guarded control process."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('review_directory', type=Path)
    parser.add_argument('--controller', action='store_true')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--one-shot', action='store_true')
    modes.add_argument('--correct-approach', action='store_true')
    parser.add_argument('--approach-only', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args, ros_args = parser.parse_known_args()
    directory = args.review_directory.resolve()
    if args.controller:
        rclpy.init(args=ros_args)
        node = AirPodsTrial(directory, one_shot=args.one_shot,
                            correct_approach=args.correct_approach,
                            approach_only=args.approach_only)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        try:
            executor.spin()
        finally:
            executor.shutdown()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return 0

    load_review(directory, approach_only=args.approach_only)
    sys.path.insert(0, str(ROOT / 'tools/bringup'))
    import eated_auto
    original = eated_auto.stages

    def stages(*stage_args, **stage_kwargs):
        for name, command in original(*stage_args, **stage_kwargs):
            if name == 'control':
                command = [sys.executable, str(Path(__file__).resolve()), str(directory),
                           '--controller']
                if args.one_shot:
                    command.append('--one-shot')
                if args.correct_approach:
                    command.append('--correct-approach')
                if args.approach_only:
                    command.append('--approach-only')
                command.extend([
                    '--ros-args', '--params-file',
                    str(ROOT / 'src/control_pkg/config/control.yaml')])
            yield name, command

    eated_auto.stages = stages
    sys.argv = [sys.argv[0], '--dry-run'] if args.dry_run else [sys.argv[0]]
    return eated_auto.main()


if __name__ == '__main__':
    raise SystemExit(main())
