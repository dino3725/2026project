"""Measure repeatable arm tracking error in an empty workspace (ROS Humble)."""

import argparse
from collections import deque
import fcntl
import json
import math
from pathlib import Path
import signal
import sys
import time

from action_msgs.msg import GoalStatus
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from analyze_arm_tracking import candidates, feedback_target, next_tracking_target
from control_pkg.control_node import OperationCancelled
from control_pkg.task_state import TaskState
from measurement_control import MeasurementControl
from pose_diagnostics import ArmChain


ROOT = Path(__file__).resolve().parents[2]
# Previously executed AirPods approach, with all objects removed for this sweep.
AIRPOD_APPROACH_DEG = (2.079, 39.381, -18.034, 23.722)


def recognition_home_route():
    """Return the empty-workspace A/B schedule and label its scored poses."""
    regression = (
        ('home', None), ('cargo', 'home'), ('home', None), ('approach', 'home'),
        ('home', None), ('approach', None), ('cargo', 'approach'), ('home', None),
    )
    reviewed = (
        ('recognition', None), ('home', None), ('approach', 'recognition_via_home'),
        ('home', None),
    )
    return regression + reviewed * 5


class TrackingSweep(MeasurementControl):
    """Run one guarded batch of MoveIt goals with the existing stop path."""

    def __init__(self, directory, corrections, feedback_trial=False, iterative_trial=False,
                 home_repeat=False, lead_in_repeat=None, recognition_home_trial=False):
        self.attempted = False
        self.phase = ''
        self.corrections = corrections
        self.feedback_trial = feedback_trial
        self.iterative_trial = (
            iterative_trial or home_repeat or lead_in_repeat is not None or recognition_home_trial)
        self.recognition_home_trial = recognition_home_trial
        self.home_repeat = home_repeat
        self.lead_in_repeat = lead_in_repeat
        self.chain = None
        if self.iterative_trial:
            model = ROOT / 'log/measured_model_20261111/measured.urdf'
            self.chain = ArmChain(model.read_text())
        self.feedback = deque(maxlen=400)
        super().__init__()
        self.journal = (directory / 'samples.jsonl').open('x', buffering=1)
        self.create_subscription(
            JointTrajectoryControllerState, '/arm_controller/controller_state',
            self.on_controller, qos_profile_sensor_data, callback_group=self.callback_group)
        self.create_subscription(
            DynamicJointState, '/dynamic_joint_states', self.on_dynamic, qos_profile_sensor_data,
            callback_group=self.callback_group)
        self.create_service(Trigger, '/measurement/tracking_sweep', self.execute,
                            callback_group=self.callback_group)

    def record(self, kind, **data):
        """Record controller and hardware samples with a shared monotonic clock."""
        with self._lock:
            if self.journal.closed:
                return
            self.journal.write(json.dumps(dict(
                t=time.monotonic(), phase=self.phase, kind=kind, **data)) + '\n')

    def on_controller(self, message):
        """Record the controller's reference and encoder feedback."""
        if (list(message.joint_names) == self.JOINT_NAMES
                and len(message.actual.positions) == len(message.desired.positions)
                == len(self.JOINT_NAMES)):
            with self._lock:
                self.feedback.append((time.monotonic(), list(message.desired.positions),
                                      list(message.actual.positions)))
        self.record('controller', names=list(message.joint_names),
                    desired=list(message.desired.positions),
                    actual=list(message.actual.positions),
                    velocity=list(message.actual.velocities))

    def on_dynamic(self, message):
        """Record only interfaces exposed by the current hardware driver."""
        self.record('hardware', values={
            name: dict(zip(value.interface_names, value.values))
            for name, value in zip(message.joint_names, message.interface_values)
            if name in (*self.JOINT_NAMES, 'battery')})

    def prepare(self, request, response):
        """Disable the inherited single-pose endpoint."""
        response.message = 'Use the explicit tracking sweep service'
        return response

    def execute(self, request, response):
        """Accept one batch after checking feedback and the stop input."""
        with self._lock:
            reason = self.blocked_reason()
            if self.attempted or self._stop_event.is_set():
                reason = 'Already attempted or stopped'
            if reason:
                response.message = reason
                return response
            self.attempted = self._preparing = True
            self._set_state(TaskState.MOVE_TO_RECOGNITION)
            self._start_operation(self.sequence)
        response.success = True
        response.message = 'Tracking sweep accepted'
        return response

    def move(self, target, operation):
        """Plan and execute with MoveIt collision checking and normal cancellation."""
        goal = MoveGroup.Goal()
        goal.request.group_name = self.move_group_name
        goal.request.allowed_planning_time = self.moveit_planning_time
        goal.request.num_planning_attempts = 3
        goal.request.max_velocity_scaling_factor = self.moveit_velocity_scale
        goal.request.max_acceleration_scaling_factor = self.moveit_acceleration_scale
        goal.request.start_state.is_diff = True
        constraints = Constraints()
        for name, position in zip(self.JOINT_NAMES, target):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=name, position=position, tolerance_above=0.001,
                tolerance_below=0.001, weight=1.0))
        goal.request.goal_constraints.append(constraints)
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        self._wait_for_server(self.move_group_client, 'MoveIt', operation)
        handle = self._send_goal(self.move_group_client, goal, operation, self.phase)
        response = self._wait_result(handle, operation, self.phase)
        if (response.status != GoalStatus.STATUS_SUCCEEDED
                or response.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f'{self.phase}: MoveIt {response.result.error_code.val}')
        self._verify_trajectory_arrival(
            response.result.planned_trajectory.joint_trajectory, operation, self.phase)

    def sequence(self, operation):
        """Repeat each task posture from different neighboring positions."""
        approach = [math.radians(value) for value in AIRPOD_APPROACH_DEG]
        poses = dict(home=self.home_pose, recognition=self.recognition_pose,
                     approach=approach, cargo=self.cargo_pose)
        order = ('home', 'recognition', 'approach', 'cargo', 'recognition',
                 'home', 'cargo', 'approach', 'home')
        if self.feedback_trial:
            order = ('home', 'cargo', 'approach', 'home', 'cargo', 'approach', 'home')
        elif self.iterative_trial:
            order = ('home', 'recognition', 'cargo', 'approach',
                     'home', 'cargo', 'recognition', 'approach', 'home')
        elif self.corrections:
            order += ('recognition', 'approach', 'home')
        if self.home_repeat:
            order = ('home', 'cargo', 'home', 'approach') * 5 + ('home',)
        elif self.lead_in_repeat:
            legs = (
                ('home', 'recognition', 'approach') if self.lead_in_repeat == 'approach'
                else ('home', 'approach', 'cargo') if self.lead_in_repeat == 'cargo'
                else ('home', 'recognition', 'approach', 'home', 'approach', 'cargo')
            )
            order = legs * 5 + ('home',)
        scored_routes = {}
        if self.recognition_home_trial:
            route = recognition_home_route()
            order = tuple(name for name, _ in route)
            scored_routes = {i: start for i, (_, start) in enumerate(route) if start}
        try:
            for index, name in enumerate(order):
                self._ensure_active(operation)
                nominal = list(poses[name])
                correction = self.corrections.get(name, [0.0] * 4)
                target = [value + delta for value, delta in zip(nominal, correction)]
                phase = f'{index + 1:02d}_{name}'
                self.hold(phase, target, nominal, operation)
                if self.feedback_trial and name == 'approach':
                    corrected = self.feedback_target(nominal)
                    if corrected is not None:
                        self.hold(f'{index + 1:02d}b_approach_corrected',
                                  corrected, nominal, operation)
                is_target = name != 'home'
                if self.lead_in_repeat:
                    previous = order[index - 1] if index else None
                    is_target = ((name == 'cargo' and previous == 'approach')
                                 or (name == 'approach' and previous == 'recognition'))
                start = order[index - 1] if self.iterative_trial and is_target else None
                if self.recognition_home_trial:
                    start = scored_routes.get(index)
                if start:
                    self.record('repeat_start', previous_pose=start)
                    self.refine_pose(phase, nominal, operation)
            self._set_state(TaskState.IDLE, operation)
            self.record('complete')
        except OperationCancelled:
            self.record('cancelled')
        except Exception as exc:
            self.record('failed', reason=str(exc))
            self._fail_operation(operation, str(exc), auto_home=False)
        finally:
            with self._lock:
                self._preparing = False

    def hold(self, phase, target, nominal, operation):
        """Move and collect the same four-second hold for each comparison."""
        self._ensure_active(operation)
        self.phase = phase
        self.record('requested', target=target, nominal=nominal)
        self.get_logger().info(f'Tracking sweep {self.phase}')
        self.move(target, operation)
        self.record('hold_start')
        self._sleep_cancelable(4.0, operation)
        self._ensure_active(operation)
        self.record('hold_end')

    def feedback_target(self, nominal):
        """Compute a single bounded correction from fresh and settled feedback."""
        target = feedback_target(nominal, self.settled_window(nominal))
        self.record('feedback_decision', correction_target=target)
        return target

    def settled_window(self, commanded):
        """Use only fresh samples whose reference matches the current command."""
        with self._lock:
            now = time.monotonic()
            if not self.feedback or now - self.feedback[-1][0] > 0.2:
                return []
            window = [(stamp, desired, actual) for stamp, desired, actual in self.feedback
                      if now - stamp <= 0.8]
        matching = [(stamp, actual) for stamp, desired, actual in window
                    if np.max(abs(np.asarray(desired) - commanded)) <= 0.002]
        if not matching or now - matching[-1][0] > 0.2 or matching[-1][0] - matching[0][0] < 0.4:
            return []
        return [actual for _, actual in matching]

    def refine_pose(self, phase, nominal, operation):
        """Replan up to three small corrections and log each stopping decision."""
        commanded = nominal
        previous = None
        for step in range(4):
            self._ensure_active(operation)
            decision = next_tracking_target(nominal, commanded, self.settled_window(commanded),
                                            self.chain, previous)
            target = decision['target']
            if target is not None and step == 3:
                decision = dict(decision, target=None, reason='step_limit')
            self.record('iterative_decision', step=step, **decision)
            if decision['target'] is None:
                break
            self.hold(f'{phase}_correction_{step + 1}', target, nominal, operation)
            previous, commanded = decision, target


def load_offsets(path):
    """Limit baseline-derived offsets to the diagnostic poses and three degrees per joint."""
    if path is None:
        return {}
    report = json.loads(path.read_text())
    offsets = candidates(report['holds'])
    if not report['sequence_complete'] or not offsets:
        raise ValueError('A complete baseline with repeatable errors is required')
    for name, values in offsets.items():
        if (name not in ('recognition', 'approach', 'cargo') or len(values) != 4
                or any(not math.isfinite(x) or abs(x) > math.radians(3) for x in values)):
            raise ValueError(f'Invalid correction for {name}')
    return offsets


def supervise(directory, baseline, feedback_trial, iterative_trial,
              home_repeat=False, lead_in_repeat=None, recognition_home_trial=False):
    """Start only joystick input, hardware, MoveIt, and the diagnostic node."""
    sys.path.insert(0, str(ROOT / 'tools/bringup'))
    from eated_auto import Processes, Readiness, preflight, stages, wait_ready

    with (ROOT / 'log/eateded.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        processes = Processes(directory)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        observer = Readiness(lambda message: print(message, flush=True))
        try:
            preflight(observer)
            for name, command in stages():
                if name in ('joy', 'hardware', 'moveit'):
                    processes.start(name, command)
                    wait_ready(name, observer, processes, 40)
            command = [
                sys.executable, str(Path(__file__).resolve()), str(directory),
                '--controller']
            if baseline is not None:
                command.extend(('--baseline', str(baseline.resolve())))
            if feedback_trial:
                command.append('--feedback-trial')
            if iterative_trial:
                command.append('--iterative-trial')
            if home_repeat:
                command.append('--home-repeat')
            if lead_in_repeat:
                command.extend(('--lead-in-repeat', lead_in_repeat))
            if recognition_home_trial:
                command.append('--recognition-home-trial')
            command.extend(('--ros-args', '--params-file',
                            str(ROOT / 'src/control_pkg/config/control.yaml')))
            processes.start('control', command)
            client = observer.node.create_client(Trigger, '/measurement/tracking_sweep')
            deadline = time.monotonic() + 25
            discovered_at = None
            while True:
                processes.check()
                observer.spin()
                if client.service_is_ready() and observer.state == 'IDLE':
                    if discovered_at is None:
                        discovered_at = time.monotonic()
                    elif time.monotonic() - discovered_at >= 1.5:
                        break
                else:
                    discovered_at = None
                if time.monotonic() >= deadline:
                    raise RuntimeError('Tracking sweep service unavailable')
            deadline = time.monotonic() + 15
            while True:
                future = client.call_async(Trigger.Request())
                while not future.done():
                    processes.check()
                    observer.spin()
                    if time.monotonic() >= deadline:
                        raise RuntimeError('Tracking sweep start timed out')
                response = future.result()
                if response.success:
                    break
                if (not response.message.startswith('No fresh ')
                        or time.monotonic() + 0.5 >= deadline):
                    raise RuntimeError(response.message)
                # Only retry explicit feedback rejections. A lost reply could
                # already have started the sweep and is handled by shutdown.
                until = time.monotonic() + 0.5
                while time.monotonic() < until:
                    processes.check()
                    observer.spin()
            timeout = 480 if home_repeat or lead_in_repeat or recognition_home_trial else 240
            deadline = time.monotonic() + timeout
            with (directory / 'samples.jsonl').open() as journal:
                while time.monotonic() < deadline:
                    processes.check()
                    observer.spin()
                    position = journal.tell()
                    line = journal.readline()
                    while line.endswith('\n'):
                        record = json.loads(line)
                        if record['kind'] == 'complete':
                            return
                        if record['kind'] in ('failed', 'cancelled'):
                            raise RuntimeError(str(record))
                        position = journal.tell()
                        line = journal.readline()
                    journal.seek(position)
            raise RuntimeError(f'Tracking sweep did not finish within {timeout} seconds')
        finally:
            try:
                if 'control' in processes.children:
                    observer.stop_control()
            finally:
                errors = processes.close()
                observer.node.destroy_node()
                rclpy.shutdown()
            if errors:
                raise RuntimeError(str(errors))


def main():
    """Run the supervisor or its diagnostic node subprocess."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path)
    parser.add_argument('--controller', action='store_true')
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument('--baseline', type=Path)
    modes.add_argument('--feedback-trial', action='store_true')
    modes.add_argument('--iterative-trial', action='store_true')
    modes.add_argument('--home-repeat', action='store_true')
    modes.add_argument('--lead-in-repeat', choices=('cargo', 'approach', 'both'))
    modes.add_argument('--recognition-home-trial', action='store_true')
    args, ros_args = parser.parse_known_args()
    corrections = load_offsets(args.baseline)
    if not args.controller:
        def interrupt(signum, frame):
            raise KeyboardInterrupt

        for signum in (signal.SIGTERM, signal.SIGHUP):
            signal.signal(signum, interrupt)
        args.directory.mkdir()
        supervise(args.directory.resolve(), args.baseline,
                  args.feedback_trial, args.iterative_trial, args.home_repeat,
                  args.lead_in_repeat, args.recognition_home_trial)
        return
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    node = TrackingSweep(args.directory, corrections, args.feedback_trial, args.iterative_trial,
                         args.home_repeat, args.lead_in_repeat, args.recognition_home_trial)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        if not node._stop_event.is_set():
            node._handle_emergency_stop('process interrupt')
    finally:
        executor.shutdown()
        with node._lock:
            node.journal.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
