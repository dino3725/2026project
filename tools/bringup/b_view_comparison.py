"""Run a stopped HOME versus RECOGNITION comparison after a marker-guided B approach."""

import math
from pathlib import Path
import time

from control_pkg.control_node import ActionOutcomeUnknown, ControlNode, OperationCancelled
from control_pkg.task_state import TaskState
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter

from marker_parking_trial import relative_pose
from pickup_localization import (
    StagingUnavailable, clear_parking_entry, inflated_parking_entry, parking_entry_candidates,
)
from pickup_marker import MarkerObserver, MarkerUnavailable, compose, correction, wrap


# ID 24 in the saved B axle frame, reconstructed from stage_scene.py's paired
# stopped.jpg / stopped_depth.npz and its stationary lidar pose (2026-11-30).
B_MARKER_REFERENCE = (.13583, -.06048, -3.12001)


# Nominal A axle pose, centred in front of the marker face.
A_MARKER_REFERENCE = (.16, 0., math.pi)


def set_camera_depth(node, op, enabled):
    """Switch the sensor stream only while the base is parked."""
    node._check_parked_drive(op)
    client = node.create_client(SetParameters, '/realsense/d435i/set_parameters',
                                callback_group=node.callback_group)
    try:
        if not client.wait_for_service(timeout_sec=2.):
            raise RuntimeError('Camera parameter service unavailable')
        param = Parameter('enable_depth', value=enabled).to_parameter_msg()
        reply = node._wait_future(client.call_async(SetParameters.Request(parameters=[param])),
                                  op, 'camera depth stream', 10.)
        if len(reply.results) != 1 or not reply.results[0].successful:
            raise RuntimeError(f'Camera rejected enable_depth={enabled}: {reply.results}')
        node.get_logger().info(f'Camera enable_depth={enabled}')
    finally:
        node.destroy_client(client)


def observe(node, op, marker_id, *, retry=True):
    observer = MarkerObserver(node)
    try:
        while True:
            try:
                return observer.observe(op, marker_id)
            except MarkerUnavailable as exc:
                if not retry or not getattr(node, 'voice_roundtrip', False):
                    raise
                node.get_logger().warn(f'Reobserving marker at rest: {exc}')
                node._check_parked_drive(op)
    finally:
        observer.close()


def turn(node, op, desired, actual, interrupted, *, reroute=False):
    attempts = 0
    while attempts < 3 or (not reroute and getattr(node, 'voice_roundtrip', False)):
        attempts += 1
        delta = wrap(desired - actual())
        if abs(delta) <= .04:
            return
        try:
            node._parking_motion(op, 'spin', delta)
        except interrupted:
            if reroute:
                raise
            continue
    if abs(wrap(desired - actual())) > .04:
        if reroute:
            raise interrupted('Heading did not converge on the selected entry')
        raise RuntimeError('B approach heading did not converge')


def staged_entry_target(node, op, marker_id, reference, observed_goals):
    """Compute the entry from fresh stationary observations without moving the base."""
    marker = observe(node, op, marker_id)
    target = correction(marker, reference)
    prior = node._map_pose()
    saved = relative_pose(prior, node.pickup)
    corroborated = False
    if marker_id == 23 and .13 < math.dist(target[:2], saved[:2]) <= .15:
        # AMCL normally waits for wheel motion. Recheck both sensors at rest
        # when their disagreement is just outside the entry tolerance.
        node._refresh_staging_prior(op, prior, lambda: node._check_parked_drive(op))
        previous = target
        marker = observe(node, op, marker_id)
        target = correction(marker, reference)
        if (math.dist(target[:2], previous[:2]) > .015
                or abs(wrap(target[2] - previous[2])) > .07):
            raise RuntimeError('A marker moved during the stationary staging check')
        prior = node._check_parked_drive(op)
        saved = relative_pose(prior, node.pickup)
        if observed_goals and .13 < math.dist(target[:2], saved[:2]) <= .15:
            # Compare the same marker from two viewpoints using wheel odometry.
            # Also check the map target actually used to plan this approach.
            map_goal, odom_goal = observed_goals
            from_map = relative_pose(prior, map_goal)
            from_wheels = relative_pose(node._parking_odom(), odom_goal)
            map_delta = math.dist(target[:2], from_map[:2])
            wheel_delta = math.dist(target[:2], from_wheels[:2])
            corroborated = (map_delta <= .13 and wheel_delta <= .06
                            and abs(wrap(target[2] - from_map[2])) <= .20
                            and abs(wrap(target[2] - from_wheels[2])) <= .16)
            node.get_logger().info(
                f'A repeated marker check: projected_map_delta_m={map_delta:.4f}, '
                f'odom_delta_m={wheel_delta:.4f}, odom_prediction={from_wheels}, '
                f'projected_map_prediction={from_map}, accepted={corroborated}')
    node.get_logger().info(f'ID {marker_id} stage marker={marker} marker_goal={target} map_goal={saved}')
    if (marker_id == 23 and node.auto_delivery and not corroborated
            and .13 < math.dist(target[:2], saved[:2]) <= .22
            and .13 <= target[0] <= .48 and abs(target[1]) <= .13
            and abs(wrap(target[2] - saved[2])) <= .30):
        node._localize_stopped(op, marker_prior=correction(node.pickup, target))
        previous = target
        target = correction(observe(node, op, marker_id), reference)
        if (math.dist(target[:2], previous[:2]) > .015
                or abs(wrap(target[2] - previous[2])) > .07):
            raise RuntimeError('A marker moved during lidar localization')
        saved = relative_pose(node._check_parked_drive(op), node.pickup)
        node.get_logger().info(f'A lidar-checked marker: marker_goal={target} map_goal={saved}')
    if (not .13 <= target[0] <= .48 or abs(target[1]) > .13
            or (math.dist(target[:2], saved[:2]) > .13 and not corroborated)
            or abs(wrap(target[2] - saved[2])) > .30):
        raise RuntimeError(
            f'ID {marker_id} geometry disagrees with staged approach: '
            f'forward_m={target[0]:.4f}, lateral_m={target[1]:+.4f}, '
            f'saved_delta_m={math.dist(target[:2], saved[:2]):.4f}, '
            f'saved_yaw_delta_rad={wrap(target[2] - saved[2]):+.4f}')
    heading = math.atan2(target[1], target[0])
    if abs(heading) > .40:
        raise RuntimeError(f'ID {marker_id} outside straight entry corridor')
    return target, heading


def marker_approach(node, op, interrupted, marker_id=24, reference=B_MARKER_REFERENCE,
                    observed_goals=None):
    node._check_parked_drive(op)
    desired = node.pickup[2]
    turn(node, op, desired, lambda: node._map_pose()[2], interrupted)
    node._sleep_cancelable(.4, op)
    while True:
        try:
            target, heading = staged_entry_target(node, op, marker_id, reference, observed_goals)
            break
        except (OperationCancelled, ActionOutcomeUnknown):
            raise
        except (ValueError, RuntimeError) as exc:
            if not getattr(node, 'voice_roundtrip', False):
                raise
            node.get_logger().warn(f'Parked at staging; rechecking marker geometry: {exc}')
            node._sleep_cancelable(1., op)
            node._check_parked_drive(op)
    drive_marker_entry(node, op, marker_id, target, heading, interrupted)


def drive_marker_entry(node, op, marker_id, target, heading, interrupted, *, reroute=False):
    """Execute one straight approach relative to the actual stationary axle pose."""
    start = node._parking_odom()

    def pose():
        return relative_pose(start, node._parking_odom())

    def yaw():
        return pose()[2]

    for _ in range(16):
        x, y, _ = pose()
        dx, dy = target[0] - x, target[1] - y
        along = dx * math.cos(heading) + dy * math.sin(heading)
        cross = -dx * math.sin(heading) + dy * math.cos(heading)
        if abs(cross) > .025:
            if reroute:
                raise interrupted('Replan from stopped lateral offset')
            raise RuntimeError('Straight approach deviated laterally')
        if along <= .012:
            break
        turn(node, op, heading, yaw, interrupted, reroute=reroute)
        try:
            node._parking_motion(op, 'advance', along, continuous=True, reroute=reroute)
        except interrupted:
            if reroute:
                raise
            continue
    else:
        if reroute:
            raise interrupted('Replan after repeated straight approaches')
        raise RuntimeError('Straight approach did not converge')
    turn(node, op, target[2], yaw, interrupted, reroute=reroute)
    node._check_parked_drive(op)
    final = pose()
    error = math.dist(final[:2], target[:2])
    node.get_logger().info(f'ID {marker_id} marker goal stopped: odom={final} position_error_m={error:.4f}')
    if error > .035:
        if reroute:
            raise interrupted(f'Entry ended {error:.3f} m outside target')
        raise RuntimeError('Stopped outside the marker goal tolerance')


def try_inflated_b_entry(node, op, goal, interrupted):
    """Use the live swept HOME footprint when NavFn rejects the final B pose."""
    prior = node._check_parked_drive(op)
    target = relative_pose(prior, goal)
    if math.hypot(*target[:2]) > .50:
        return False
    odom = node._parking_odom()
    local = node._parking_scene()
    # The global map includes keepout and publishes at 1 Hz; local publishes at 5 Hz.
    global_scene = node._parking_cells(node.global_parking_grid, 'map', 2_000_000_000)
    if local is None or global_scene is None:
        node.get_logger().info('B final approach: waiting for fresh global and local grids')
        return False
    choice = inflated_parking_entry(global_scene[1:], local[1:4], prior, odom, local[4], goal, target)
    if choice is None:
        return False
    entry, setback = choice
    node.get_logger().info(f'B footprint entry: cost=253, setback={setback:.3f} m')
    try:
        drive_marker_entry(node, op, 24, entry, math.atan2(entry[1], entry[0]), interrupted, reroute=True)
    except interrupted as exc:
        node.get_logger().info(f'B footprint entry interrupted: {exc}')
        return False
    parked = node._check_parked_drive(op)
    node._report_waypoint_stop('B footprint parking', parked, goal)
    return (math.dist(parked[:2], goal[:2]) <= .05 and
            abs(wrap(parked[2] - goal[2])) <= .08)


def approach_registered_box(node, op, interrupted, marker_id):
    """Approach the selected waypoint using its own marker's parking reference."""
    label, reference = {23: ('A', A_MARKER_REFERENCE), 24: ('B', B_MARKER_REFERENCE)}[marker_id]
    site = node.pickup
    stage = compose(site, (-.30, 0., 0.))
    footprint_entry = node.supervised_a_roundtrip and marker_id == 24

    def finish_with_nav2():
        while True:
            node.get_logger().info(f'Replanning to registered {label} from current pose with Nav2')
            try:
                return node._drive_to_waypoint(
                    op, node._check_parked_drive(op), site, carrying=False, optional_staging=footprint_entry,
                    waypoint_label=f'{label} final approach', behavior_tree=node.pickup_approach_tree)
            except StagingUnavailable:
                if not footprint_entry:
                    raise
                if try_inflated_b_entry(node, op, site, interrupted):
                    return True
                node._sleep_cancelable(1., op)

    far_odom = None
    try:
        sighting = correction(observe(node, op, marker_id, retry=False), reference)
    except MarkerUnavailable as exc:
        node.get_logger().info(f'Using {label} registration after box identification: {exc}')
    else:
        projected = compose(node._check_parked_drive(op), sighting)
        if math.dist(projected[:2], site[:2]) <= .22 and abs(wrap(projected[2] - site[2])) <= .35:
            far_odom = compose(node._parking_odom(), sighting)
    try:
        arrived = node._drive_to_waypoint(
            op, node._check_parked_drive(op), stage, carrying=False, optional_staging=True,
            waypoint_label=f'{label} staging', behavior_tree=node.pickup_approach_tree)
    except StagingUnavailable:
        return finish_with_nav2()
    if not arrived:
        return False
    # The staging waypoint faces the selected box.
    near = None
    try:
        near = correction(observe(node, op, marker_id, retry=False), reference)
    except MarkerUnavailable as exc:
        node.get_logger().info(f'{label} staging: using registered pose after {exc}')
    prior = node._check_parked_drive(op)
    saved = relative_pose(prior, site)
    start = node._parking_odom()
    far = relative_pose(start, far_odom) if far_odom is not None else None
    candidates = parking_entry_candidates(saved, near, far)
    if node.supervised_a_roundtrip:
        if candidates and candidates[0][0] != 'registered':
            name, target = candidates[0]
            goal = compose(prior, target)
            node.get_logger().info(f'{label} entry: {name}, map goal={goal}')
            try:
                return node._drive_to_waypoint(
                    op, prior, goal, carrying=False, optional_staging=True,
                    waypoint_label=f'{label} marker parking', behavior_tree=node.pickup_approach_tree)
            except StagingUnavailable:
                if footprint_entry and try_inflated_b_entry(node, op, goal, interrupted):
                    return True
                return finish_with_nav2()
        return finish_with_nav2()
    scene = node._parking_scene()
    if scene is not None:
        _, grid, resolution, origin, corners = scene
        for name, target in candidates:
            if not clear_parking_entry(grid, resolution, origin, corners, start, target):
                continue
            heading = math.atan2(target[1], target[0])
            node.get_logger().info(f'{label} entry: {name}, target={target}, marker={near}')
            try:
                drive_marker_entry(node, op, marker_id, target, heading, interrupted, reroute=True)
                return True
            except interrupted as exc:
                node.get_logger().info(f'{label} straight entry interrupted: {exc}')
                break
    return finish_with_nav2()


def observe_at_pickup(node, op):
    node._lock_navigation()
    set_camera_depth(node, op, True)
    if not node.supervised_a_roundtrip:
        node.current_target_class = 'coke'
    node._publish_target()
    if node.b_marker_pick:
        if node.auto_delivery:
            node.aligned_pickup = node._check_parked_drive(op)
        node._set_state(TaskState.MOVE_TO_RECOGNITION, op)
        ControlNode._recognition_pick_sequence(node, op)
        return
    for label, positions in [('HOME', node.home_pose), ('RECOGNITION', node.recognition_pose)]:
        if label == 'RECOGNITION':
            node._set_state(TaskState.MOVE_TO_RECOGNITION, op)
            node._move_marker_arm(positions, op, label)
        node._sleep_cancelable(node.recognition_settle, op)
        node._set_state(TaskState.VISION_SEARCH, op)
        for trial in range(1, 4):
            started = time.monotonic()
            try:
                result = node._find_object(op)
                xyz = (result.x, result.y, result.z)
                if not all(map(math.isfinite, xyz)):
                    raise RuntimeError('Nonfinite object position')
                outcome = f'PASS base_xyz_m={xyz}'
            except (OperationCancelled, ActionOutcomeUnknown):
                raise
            except RuntimeError as exc:
                outcome = f'FAIL {exc}'
            node.get_logger().info(
                f'COKE comparison {label} {trial}/3 {outcome} elapsed_s={time.monotonic()-started:.2f}')
    node._set_state(TaskState.RETURN_HOME, op)
    node._move_marker_arm(node.home_pose, op, 'HOME')
    node._finish_task(op)


def resume_a_at_can(node, op):
    """Use a fresh can observation to finish the interrupted straight entry at A."""
    node._check_parked_drive(op)
    if node.auto_delivery:
        # For a hand-parked round trip, evaluate the actual grasp from rest.
        # The first base motion should be the loaded backup after the pick.
        observe_at_pickup(node, op)
        return
    node.current_target_class = 'coke'
    node._publish_target()
    node._set_state(TaskState.MOVE_TO_RECOGNITION, op)
    node._move_marker_arm(node.recognition_pose, op, 'RECOGNITION')
    node._sleep_cancelable(node.recognition_settle, op)
    node._set_state(TaskState.VISION_SEARCH, op)
    point = node._find_object(op)
    # Successful stationary picks used a front surface 0.246–0.273 m ahead.
    distance = point.x - .27
    if not all(map(math.isfinite, (distance, point.y, point.z))) or not (
            -.035 <= distance <= .15 and abs(point.y) <= .08 and .09 < point.z < .22):
        raise RuntimeError('Can observation outside short A entry range')
    node._move_marker_arm(node.home_pose, op, 'HOME')
    node._set_state(TaskState.DRIVE_TO_PICKUP, op)
    set_camera_depth(node, op, False)
    start = node._parking_odom()
    node.get_logger().info(f'A can-based straight entry: surface_x={point.x:.3f}, target={distance:.3f} m')
    for _ in range(5):
        forward, left, angle = relative_pose(start, node._parking_odom())
        if abs(left) > .015 or abs(angle) > .06 or not -.008 <= forward <= max(0., distance) + .015:
            raise RuntimeError('A final entry departed its odometry corridor')
        remaining = distance - forward
        if remaining <= .008:
            node.get_logger().info(f'A final entry stopped: forward={forward:.3f} m')
            observe_at_pickup(node, op)
            return
        step = min(.045, remaining)
        node._wait_for_final_clearance(op, step)
        node._parking_motion(op, 'advance', step)
    raise RuntimeError('A final straight entry did not converge')


def run_comparison(node, op, interrupted):
    if node.resume_a_final:
        resume_a_at_can(node, op)
        return
    set_camera_depth(node, op, False)
    if node.view_stage_start:
        if node.marker_pick_site == 'a':
            marker_approach(node, op, interrupted, 23, A_MARKER_REFERENCE)
        else:
            marker_approach(node, op, interrupted)
        observe_at_pickup(node, op)
        return
    if not node.start_at_observation:
        transit_tree = (str(Path(node.tree).with_name('observation_transit.xml'))
                        if node.supervised_a_roundtrip or node.marker_pick_site == 'a' else None)
        origin = None if node.supervised_a_roundtrip else node.waiting
        if not node._drive_to_waypoint(op, origin, node.observation, carrying=False,
                                       waypoint_label='observation', behavior_tree=transit_tree):
            return
    node._check_parked_drive(op)
    marker_id = node._observe_box_at_stop(op)
    if node.supervised_a_roundtrip:
        with node._lock:
            node._ensure_active(op)
            node._select_box(marker_id)
    else:
        expected = 23 if node.marker_pick_site == 'a' else 24
        while marker_id != expected and getattr(node, 'voice_roundtrip', False):
            node.get_logger().warn(f'Waiting for coke at {node.marker_pick_site.upper()}; observed ID {marker_id}')
            node._sleep_cancelable(1., op)
            marker_id = node._observe_box_at_stop(op)
        if marker_id != expected:
            node.get_logger().warn(f'Pickup paused: coke at marker {marker_id}, requested {expected}')
            node._finish_task(op)
            return
    if getattr(node, 'voice_roundtrip', False) and (node.supervised_a_roundtrip or marker_id == 23):
        if approach_registered_box(node, op, interrupted, marker_id):
            observe_at_pickup(node, op)
        return
    x, y, yaw = node.pickup
    stage = (x - .30 * math.cos(yaw), y - .30 * math.sin(yaw), yaw)
    reference = B_MARKER_REFERENCE
    observed_goals = None
    if marker_id == 23:
        # First A trial: park centred 16 cm from the marker face. This is
        # nominal geometry, not the empirically reconstructed B reference.
        reference = A_MARKER_REFERENCE
        while True:
            measured = observe(node, op, marker_id)
            local_goal = correction(measured, reference)
            projected = compose(node._check_parked_drive(op), local_goal)
            observed_goals = (projected, compose(node._parking_odom(), local_goal))
            if (math.dist(projected[:2], node.pickup[:2]) <= .22
                    and abs(wrap(projected[2] - yaw)) <= .35):
                break
            reason = f'A marker goal {projected} inconsistent with saved A {node.pickup}'
            if not getattr(node, 'voice_roundtrip', False):
                raise RuntimeError(reason)
            node.get_logger().warn(reason)
            node._sleep_cancelable(1., op)
        stage = compose(projected, (-.30, 0., 0.))
        node.get_logger().info(
            f'A staged approach: projected={projected}, stage={stage}, '
            f'observation_odom_goal={observed_goals[1]}')
    origin = node._check_parked_drive(op) if node.assume_observation else node.observation
    if node._drive_to_waypoint(op, origin, stage, carrying=False,
                              waypoint_label=f'ID {marker_id} marker staging', behavior_tree=node.pickup_approach_tree,
                              position_only=True):
        marker_approach(node, op, interrupted, marker_id, reference, observed_goals)
        observe_at_pickup(node, op)
