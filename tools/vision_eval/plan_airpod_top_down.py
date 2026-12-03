"""Request read-only MoveIt plans for an AirPods recognition-audit result."""

import argparse
import ast
import json
from pathlib import Path
import re
from time import monotonic
import xml.etree.ElementTree as ET

from geometry_msgs.msg import Pose
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetCartesianPath, GetMotionPlan
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState

from airpod_alignment import joint_limit_headroom_deg
from calibration_plan import JOINTS, fk
from screen_grasp_path import trajectory_samples


ROOT = Path(__file__).resolve().parents[2]


def audit_targets(directory):
    """Read the latest inferred case top from a successful recognition audit."""
    text = (directory / 'control.log').read_text()
    end = text.rsplit('Fetch target accepted: ', 1)
    if (len(end) != 2 or not end[-1].startswith('airpod;')
            or 'Pick motion skipped' not in end[-1] or 'Arm HOME complete' not in end[-1]):
        raise ValueError('The latest AirPods audit must finish and return HOME')
    if 'source=airpod_nominal_top_plane' not in (
            directory / 'vision.log').read_text().rsplit('Target requested: airpod', 1)[-1]:
        raise ValueError('The latest run did not record a nominal AirPods top-plane observation')
    match = re.search(r'Grasp profile airpod .*surface=(\([^)]*\)),', end[-1])
    if not match:
        raise ValueError('The latest AirPods audit has no B1 target')
    x, y, top = ast.literal_eval(match[1])
    if not np.isfinite([x, y, top]).all():
        raise ValueError('Nonfinite audit coordinates')
    return np.array([x, y, top])


def pregrasp_joints(xml, target, pitch_deg=45.):
    """Solve a reviewed tool pitch for the approach endpoint."""
    root = ET.fromstring(xml)
    limits = np.array([
        [float(root.find(f"./joint[@name='{name}']/limit").get(bound))
         for bound in ('lower', 'upper')]
        for name in JOINTS
    ])
    yaw_joint = root.find("./joint[@name='joint1']/origin")
    base_joint = root.find("./joint[@name='base_fixed']/origin")
    origin = np.fromstring(yaw_joint.get('xyz'), sep=' ') + np.fromstring(
        base_joint.get('xyz'), sep=' ')
    yaw = np.arctan2(target[1] - origin[1], target[0] - origin[0])
    rotation = (Rotation.from_euler('z', yaw) *
                Rotation.from_euler('y', pitch_deg, degrees=True))

    def residual(q):
        transform = fk(xml, dict(zip(JOINTS, q)))
        error = (rotation.inv() * Rotation.from_matrix(transform[:3, :3])).as_rotvec()
        return np.r_[transform[:3, 3] - target, .1 * error]

    seeds = ([yaw, .6, -.5, .7], [yaw, 1.1, -.8, .5], [yaw, -.4, .8, .3])
    fits = [least_squares(residual, seed, bounds=(limits[:, 0], limits[:, 1]))
            for seed in seeds]
    best = min(fits, key=lambda fit: np.linalg.norm(fit.fun))
    if np.linalg.norm(best.fun) > .001:
        raise ValueError(f'Cannot reach the {pitch_deg:g}-degree approach pose')
    return best.x, rotation


def state(names, positions):
    """Model the fingers open without changing their physical position."""
    values = dict(zip(names, positions))
    values.update(gripper_left_joint=.019, gripper_right_joint=.019)
    result = RobotState(is_diff=True)
    result.joint_state.name = list(values)
    result.joint_state.position = list(map(float, values.values()))
    return result


def endpoint(trajectory):
    """Read the final four arm joints in their expected order."""
    if not trajectory.points or set(trajectory.joint_names) != set(JOINTS):
        raise ValueError('Planner returned an empty or unexpected arm trajectory')
    return dict(zip(trajectory.joint_names, trajectory.points[-1].positions))


def review_line(xml, trajectory, start, end, orientation):
    """Measure deviation from the requested vertical line and fixed tool pitch."""
    data = message_to_ordereddict(trajectory)
    samples, motion_bound = trajectory_samples(data['points'])
    frames = [fk(xml, dict(zip(trajectory.joint_names, q))) for q in samples]
    points = np.asarray([frame[:3, 3] for frame in frames])
    deviations = np.linalg.norm(points[:, :2] - start[:2], axis=1)
    angles = [(orientation.inv() * Rotation.from_matrix(frame[:3, :3])).magnitude()
              for frame in frames]
    progress = np.sign(end[2] - start[2]) * points[:, 2]
    metrics = {
        'max_xy_error_mm': float(max(deviations) * 1000),
        'max_pitch_and_yaw_error_deg': float(np.rad2deg(max(angles))),
        'end_error_mm': float(np.linalg.norm(points[-1] - end) * 1000),
        'max_reverse_z_step_mm': float(max(0., -min(np.diff(progress))) * 1000),
        'between_sample_motion_bound_mm': motion_bound * 1000,
    }
    metrics['within_screening_limits'] = (
        metrics['max_xy_error_mm'] <= 4.
        and metrics['max_pitch_and_yaw_error_deg'] <= 4.
        and metrics['end_error_mm'] <= 4.
        and metrics['max_reverse_z_step_mm'] <= 1.
    )
    return metrics


def main():
    """Save approach, descent and 30 mm ascent diagnostics without execution."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('audit_directory', type=Path)
    parser.add_argument('--pitch-deg', type=float, choices=(40., 42.5, 45., 47.5, 50.),
                        default=45.)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--approach-clearance-mm', type=float, default=50.)
    parser.add_argument('--approach-only', action='store_true')
    parser.add_argument('--approach-y-offset-mm', type=float, default=0.)
    args = parser.parse_args()
    if not 50. <= args.approach_clearance_mm <= 100.:
        parser.error('approach clearance must be between 50 and 100 mm')
    if (not np.isfinite(args.approach_y_offset_mm)
            or abs(args.approach_y_offset_mm) > 10.
            or (args.approach_y_offset_mm and not args.approach_only)):
        parser.error('Y offset requires approach-only and must be within 10 mm')
    directory = args.audit_directory
    report = {'scope': 'Read-only geometry and planning. No payload or execution approval.',
              'pitch_deg': args.pitch_deg}
    node = None
    try:
        top = audit_targets(directory)
        xml = (ROOT / 'log/measured_model_20261111/measured.urdf').read_text()
        approach = top + [0., args.approach_y_offset_mm / 1000.,
                          args.approach_clearance_mm / 1000.]
        pick = top + [0., 0., .010]
        lift = pick + [0., 0., .030]
        joints, orientation = pregrasp_joints(xml, approach, args.pitch_deg)
        root = ET.fromstring(xml)
        limits = [[float(root.find(f"./joint[@name='{name}']/limit").get(bound))
                   for bound in ('lower', 'upper')] for name in JOINTS]
        headroom = joint_limit_headroom_deg(joints, limits)
        report['approach_joint_limit_headroom_deg'] = headroom
        if args.approach_only and headroom < 5.:
            raise ValueError(f'Approach joint headroom {headroom:.2f} deg is below 5')
        report['targets_m'] = dict(observed_top=top.tolist(),
                                   approach=approach.tolist(),
                                   pick=pick.tolist(), lift=lift.tolist())
        rclpy.init(args=[])
        node = rclpy.create_node('airpod_read_only_path_review')
        planner = node.create_client(GetMotionPlan, '/plan_kinematic_path')
        cartesian = node.create_client(GetCartesianPath, '/compute_cartesian_path')
        if not planner.wait_for_service(timeout_sec=5.) or not cartesian.wait_for_service(
                timeout_sec=5.):
            raise RuntimeError('MoveIt planning services unavailable. Keep the audit running.')

        def call(client, request):
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=12.)
            if not future.done() or future.result() is None:
                raise RuntimeError('MoveIt planning service timed out')
            return future.result()

        received = []
        node.create_subscription(JointState, '/joint_states', received.append,
                                 qos_profile_sensor_data)
        deadline = monotonic() + 5.
        reading = None
        while monotonic() < deadline and reading is None:
            rclpy.spin_once(node, timeout_sec=.1)
            if received and set(JOINTS).issubset(received[-1].name):
                reading = received[-1]
        if reading is None:
            raise RuntimeError('No fresh arm joint feedback')

        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = 'arm'
        motion.start_state = state(reading.name, reading.position)
        motion.allowed_planning_time = 3.
        motion.num_planning_attempts = 3
        motion.max_velocity_scaling_factor = .10
        motion.max_acceleration_scaling_factor = .10
        motion.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(angle), tolerance_above=.001,
                            tolerance_below=.001, weight=1.)
            for name, angle in zip(JOINTS, joints)
        ])]
        result = call(planner, request).motion_plan_response
        report['approach'] = {
            'code': result.error_code.val,
            'trajectory': message_to_ordereddict(result.trajectory.joint_trajectory),
        }
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise ValueError('No path from current arm state to the approach target')
        current = endpoint(result.trajectory.joint_trajectory)

        legs = [] if args.approach_only else [
            ('descent', approach, pick), ('lift', pick, lift)]
        for name, start, finish in legs:
            request = GetCartesianPath.Request()
            request.header.frame_id = 'base_link'
            request.start_state = state(current, current.values())
            request.group_name = 'arm'
            request.link_name = 'end_effector_link'
            request.max_step = .004
            request.revolute_jump_threshold = .35
            request.avoid_collisions = True
            request.max_velocity_scaling_factor = .10
            request.max_acceleration_scaling_factor = .10
            point = Pose()
            point.position.x, point.position.y, point.position.z = map(float, finish)
            point.orientation.x, point.orientation.y, point.orientation.z, point.orientation.w = (
                map(float, orientation.as_quat()))
            request.waypoints = [point]
            result = call(cartesian, request)
            joint_path = result.solution.joint_trajectory
            report[name] = {'code': result.error_code.val, 'fraction': result.fraction,
                            'trajectory': message_to_ordereddict(joint_path)}
            if (result.error_code.val != MoveItErrorCodes.SUCCESS or result.fraction < 1. - 1e-9
                    or len(joint_path.points) < 2):
                raise ValueError(f'{name}: incomplete Cartesian path')
            report[name]['line_review'] = review_line(xml, joint_path, start, finish, orientation)
            if not report[name]['line_review']['within_screening_limits']:
                raise ValueError(f'{name}: planned path drifts from the vertical line or pitch')
            current = endpoint(joint_path)
        report['result'] = ('approach plan passed the kinematic checks'
                            if args.approach_only else
                            'three plans passed the kinematic checks')
    except (ValueError, RuntimeError, OSError) as exc:
        report['result'] = str(exc)
    finally:
        if node is not None:
            node.destroy_node()
            rclpy.shutdown()
        path = args.output or directory / 'airpod_read_only_plan.json'
        path.write_text(json.dumps(report, indent=2) + '\n')
        print(report['result'])
        print(path)
    return 0 if 'passed the kinematic checks' in report['result'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
