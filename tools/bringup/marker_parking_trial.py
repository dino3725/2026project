"""Compare marker-derived B parking targets with the same guarded base actions."""

import math

from pickup_marker import MarkerObserver, compose, correction, wrap


def trial_target(marker, saved=None):
    """Park the axle 18 cm in front of the outward face, facing the marker."""
    if not all(map(math.isfinite, marker)):
        raise ValueError('Invalid marker pose')
    target = compose(marker, (.18, 0., math.pi))
    if saved is None:
        return target
    if math.dist(saved[:2], target[:2]) > .20 or abs(wrap(saved[2] - target[2])) > .35:
        raise ValueError('Map and marker parking estimates disagree beyond 20 cm or 20 deg')
    return ((saved[0] + target[0]) / 2, (saved[1] + target[1]) / 2,
            wrap(target[2] + wrap(saved[2] - target[2]) / 2))


def relative_pose(frame, point):
    """Express a pose in a stationary reference frame."""
    return compose(correction((0., 0., 0.), frame), point)


def route_points(target, right_angle):
    """Optionally enter the terminal approach line at a right angle."""
    if not right_angle:
        return [target[:2]]
    c, s = math.cos(target[2]), math.sin(target[2])
    left = -s * target[0] + c * target[1]
    return [(-s * left, c * left), target[:2]]


def run_trial(node, operation_id):
    """Only wheel odometry feeds the controller once the departure target is frozen."""
    number = node.marker_parking_trial
    node._check_parked_drive(operation_id)
    observer = MarkerObserver(node)
    try:
        marker = observer.observe(operation_id, 24)
    finally:
        observer.close()
    start = node._parking_odom()
    saved = relative_pose(node._map_pose(), node.pickup) if number >= 3 else None
    target = trial_target(marker, saved)
    log = node.get_logger().info
    log(f'Marker trial {number}: observed={marker}, saved_relative={saved}, target={target}')
    if not .30 <= target[0] <= 1.2 or abs(target[1]) > .65 or abs(target[2]) > .55:
        raise ValueError('Target outside forward observation-to-box test area')

    def current():
        node._ensure_active(operation_id)
        return relative_pose(start, node._parking_odom())

    def turn_to(heading):
        for _ in range(3):
            turn = wrap(heading - current()[2])
            if abs(turn) <= .035:
                return
            node._parking_motion(operation_id, 'spin', turn)
        if abs(wrap(heading - current()[2])) > .035:
            raise RuntimeError('Could not align with the trial leg')

    for point in route_points(target, number in (2, 4)):
        p = current()
        dx, dy = point[0]-p[0], point[1]-p[1]
        if math.hypot(dx, dy) < .018:
            continue
        heading = math.atan2(dy, dx)
        turn_to(heading)
        for _ in range(14):
            p = current()
            dx, dy = point[0]-p[0], point[1]-p[1]
            along = dx * math.cos(heading) + dy * math.sin(heading)
            lateral = -dx * math.sin(heading) + dy * math.cos(heading)
            if abs(lateral) > .035:
                raise RuntimeError('Cross-track deviation exceeded 3.5 cm')
            if along <= .015:
                break
            turn_to(heading)
            distance = min(.14, along)
            # Nav2 checks every leg. Its final approach also requires two fresh grids.
            remaining = math.dist(p[:2], target[:2])
            if remaining <= .18:
                distance = min(distance, .045)
                node._wait_for_final_clearance(operation_id, distance)
            else:
                distance = min(distance, max(.015, remaining - .16))
            node._parking_motion(operation_id, 'advance', distance)
        else:
            raise RuntimeError('Straight section did not converge')
    turn_to(target[2])
    node._check_parked_drive(operation_id)
    actual = current()
    distance = math.dist(actual[:2], target[:2])
    angle = wrap(actual[2] - target[2])
    log(f'Marker trial {number} stopped: odom_relative={actual}, '
        f'target_error_m={distance:.4f}, target_error_rad={angle:.4f}')
    if distance > .04 or abs(angle) > .075:
        raise RuntimeError('Stopped outside calculated target tolerance')
