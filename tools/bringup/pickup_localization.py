"""Validate repeated stationary scan-to-map matches in the pickup area."""

import math
from statistics import median


class InconsistentScans(ValueError):
    """Individually plausible map poses did not agree while stopped."""


def confirmed_scan_pose(reports, prior):
    """Accept three distinct, consistent scans near the current localization."""
    if len(reports) != 3 or len({r['scan_stamp_ns'] for r in reports}) != 3:
        raise ValueError('Three distinct stationary scans required')
    poses = []
    for report in reports:
        best = report['best']
        pose = tuple(best[k] for k in ('x', 'y', 'yaw'))
        if (not all(map(math.isfinite, pose)) or not 0 <= best['score_m'] <= .04
                or report['independent_search_agreement'] < 2
                or math.dist(prior[:2], pose[:2]) > .18
                or abs(math.remainder(pose[2] - prior[2], math.tau)) > .18):
            raise ValueError('Uncertain scan match or excessive localization correction')
        for previous in poses:
            if (math.dist(previous[:2], pose[:2]) > .05
                    or abs(math.remainder(previous[2] - pose[2], math.tau)) > .06):
                raise InconsistentScans('Stationary lidar matches disagree')
        poses.append(pose)
    yaw = prior[2] + median(math.remainder(p[2] - prior[2], math.tau) for p in poses)
    return median(p[0] for p in poses), median(p[1] for p in poses), yaw


def scan_pose_request(pose, stamp):
    """Seed Humble AMCL with the measured pose and a nonzero uncertainty."""
    from nav2_msgs.srv import SetInitialPose

    request = SetInitialPose.Request()
    msg = request.pose
    msg.header.frame_id = 'map'
    msg.header.stamp = stamp
    x, y, yaw = pose
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = .03**2
    msg.pose.covariance[35] = .035**2
    return request


def b_repeat_correction(previous, current, target):
    """Allow another approach only after a measured reduction in lateral error."""
    x, y, heading = target
    c, s = math.cos(heading), math.sin(heading)
    dx, dy = current[0] - x, current[1] - y
    left = abs(-s*dx + c*dy)
    old_left = abs(-s*(previous[0] - x) + c*(previous[1] - y))
    return (-.18 <= c*dx + s*dy <= -.03 and left <= .04 and old_left - left >= .02
            and abs(math.remainder(current[2] - heading, math.tau)) <= .075)


def b_centerline_actions(pose, target):
    """Plan a lateral correction from a square scan before the tight final straight."""
    if not all(map(math.isfinite, (*pose, *target))):
        raise ValueError('Non-finite B parking pose')
    x, y, yaw = target
    dx, dy = pose[0] - x, pose[1] - y
    forward = dx * math.cos(yaw) + dy * math.sin(yaw)
    left = -dx * math.sin(yaw) + dy * math.cos(yaw)
    heading = math.remainder(pose[2] - yaw, math.tau)
    # The installed footprint checker found more clearance on the right of
    # the centerline at this fixed box. Only the approach lane is offset.
    lane_error = left + .010
    # Near B the preferred lane can differ from a feasible straight approach
    # by just a few mm of scan variation. Project the current heading and
    # budget 1 cm of lateral drift per 10 cm traveled (observed at B).
    # Stop and remeasure after each collision-checked leg.
    if (-.155 <= forward < -.032 and abs(heading) <= .035
            and math.hypot(forward, left) > .04):
        run = -forward - .032
        lateral_bound = abs(left + run * math.tan(heading)) + .10 * run
        if math.hypot(.032, lateral_bound) <= .037:
            entry = math.sqrt(.037**2 - left**2)
            return (('advance', min(.045, -forward - entry)),)
        # A short straight approach may satisfy the actual
        # arrival radius but miss its 3 mm planning reserve. Advance one
        # short step, stay behind the stand-off and then take a fresh scan.
        if math.hypot(.032, lateral_bound) <= .04:
            return (('advance', min(.020, run)),)
    if (-.105 < forward < -.015 and abs(left) <= .06 and abs(lane_error) > .018
            and math.hypot(forward, left) > .04 and abs(heading) <= .075):
        return (('back_up', min(.15, .25 + forward)),)
    if not (-.26 <= forward <= -.105 and abs(left) <= .12):
        return ()
    # A pure turn changed the matched lateral coordinate by up to 2 cm.
    # Measure at the taught heading before deciding how far sideways to drive.
    if abs(heading) > .035:
        return (('spin', -heading),)
    if abs(lane_error) <= .010:
        return (('advance', .045),)
    run = min(.095, -forward - .13)
    if run < .025:
        return (('back_up', min(.15, .25 + forward)),)
    # Stop well before the box and restore the taught heading, then observe again.
    turn = max(-.48, min(.48, math.atan2(-lane_error, run)))
    return (('spin', turn - heading), ('advance', run / math.cos(turn)), ('spin', -turn))


def b_parking_step(pose, target):
    """Plan one bounded spin or straight leg in the registered B frame (meters/radians)."""
    if not all(map(math.isfinite, (*pose, *target))):
        raise ValueError('Non-finite B parking pose')
    x, y, yaw = target
    dx, dy = pose[0] - x, pose[1] - y
    c, s = math.cos(yaw), math.sin(yaw)
    forward, left = dx*c + dy*s, -dx*s + dy*c
    heading = math.remainder(pose[2] - yaw, math.tau)
    # The low box abuts the front of the padded footprint at the nominal center.
    # Aim inside the existing 4 cm arrival circle on the accessible side.
    stand_back = .028
    error = math.hypot(forward, left)
    if error <= .04 and abs(heading) <= .075:
        return 'done', 0.
    if not (-.55 <= forward <= .012 and abs(left) <= .17):
        raise ValueError('Outside the measured B approach corridor')
    if error <= .04:
        desired = 0.
    elif forward < -.14:
        # Remove lateral error while there is turning room. Near the box,
        # targeting its center diagonally would swing a front corner into it.
        # In both approaches on 11/30, squaring from a rightward heading
        # shifted the lateral scan estimate left by 15–20 mm. Allow for
        # that change only when planning the intermediate intercept.
        square_left = left + (.015 if forward < -.18 and left > .009 else 0.)
        desired = (math.atan2(-square_left, max(.055, min(.14, -forward - .135)))
                   if abs(square_left) > .009 else 0.)
        desired = max(-.48, min(.48, desired))
    elif math.hypot(stand_back, left) > .04 and forward >= -.14:
        # Regain steering distance along the approach, with Nav2 checking reverse travel.
        if abs(heading) > .08:
            return 'spin', -heading
        return 'back_up', min(.15, .24 + forward)
    else:
        desired = 0.
    turn = math.remainder(desired - heading, math.tau)
    turn_tolerance = .085 if forward < -.19 else .045
    if abs(turn) > turn_tolerance:
        return 'spin', turn
    # Aim 3 mm inside the original arrival circle. With a well-centered
    # approach, stop earlier instead of always driving to the 28 mm line.
    entry = math.sqrt(max(0., .037**2 - left**2))
    remaining = -forward - max(stand_back, entry)
    if remaining <= .001:
        raise ValueError('No forward clearance remains within the B approach corridor')
    # Stop for another independent scan before crossing the final approach gate.
    distance = min(.14, remaining)
    if forward < -.23:
        distance = min(distance, -forward - .20)
    else:
        distance = min(distance, .045)
    if abs(desired) > .10:
        # Never follow a diagonal into the box; straighten while there is turning room.
        distance = min(distance, max(.015, -forward - .14))
    return 'advance', distance


def b_resume_seed(reports, start, target):
    """Accept only a verified parked robot inside the final straight approach area."""
    if len(reports) != 3:
        raise ValueError('B parking restart requires three stopped scans')
    pose = confirmed_scan_pose(reports, (*start[:2], reports[0]['best']['yaw']))
    dx, dy = pose[0] - target[0], pose[1] - target[1]
    c, s = math.cos(target[2]), math.sin(target[2])
    if (not -.27 <= dx*c + dy*s <= -.015 or abs(-dx*s + dy*c) > .06
            or abs(math.remainder(pose[2] - target[2], math.tau)) > .26):
        raise ValueError('Robot is outside the B parking restart corridor')
    return pose



def near_b_reference(pose, target):
    """Use the B teaching view only in the final approach where the scans overlap."""
    return (math.dist(pose[:2], target[:2]) <= .25
            and abs(math.remainder(pose[2] - target[2], math.tau)) <= .52)


def move_footprint(corners, start, current):
    """Move the parked odom footprint with the base, including its asymmetric offset."""
    yaw = current[2] - start[2]
    c, s = math.cos(yaw), math.sin(yaw)
    return [(current[0] + c*(x-start[0]) - s*(y-start[1]),
             current[1] + s*(x-start[0]) + c*(y-start[1])) for x, y in corners]


class StagingUnavailable(Exception):
    """Nav2 exhausted its path recovery on the optional staging waypoint."""


def parking_entry_candidates(saved, near, far):
    """Return straight entries in the stopped base frame, in order of preference."""
    if not all(map(math.isfinite, saved)):
        raise ValueError('Invalid registered pickup pose')
    options = []
    if near is not None and all(map(math.isfinite, near)):
        # Two repeatable sightings can still disagree once transformed to the map.
        # Keep the taught lateral line when they agree only on the forward range.
        valid = (math.dist(near[:2], saved[:2]) <= .15
                 and abs(math.remainder(near[2] - saved[2], math.tau)) <= .30)
        if valid:
            if (far is not None and math.dist(near[:2], far[:2]) <= .06
                    and abs(math.remainder(near[2] - far[2], math.tau)) <= .16):
                options.append(('marker', near))
            c, s = math.cos(saved[2]), math.sin(saved[2])
            along = (near[0] - saved[0])*c + (near[1] - saved[1])*s
            options.append(('registered line, marker range',
                            (saved[0] + along*c, saved[1] + along*s, saved[2])))
    options.append(('registered', saved))
    return [(name, pose) for name, pose in options
            if .13 <= pose[0] <= .48 and abs(math.atan2(pose[1], pose[0])) <= .40
            and math.hypot(*pose[:2]) <= .50]


def clear_parking_entry(grid, resolution, origin, corners, start, target):
    """Preview both turns and the straight leg on the same stationary costmap."""
    angle = math.atan2(target[1], target[0])
    heading = start[2] + angle
    distance = math.hypot(*target[:2])
    end_xy = (start[0] + distance*math.cos(heading), start[1] + distance*math.sin(heading))

    def clear_at(xy, yaw, sweep):
        polygon = move_footprint(corners, start, (*xy, yaw))
        return clear_forward_footprint(grid, resolution, origin, polygon, yaw, sweep)

    def clear_turn(xy, yaw, delta):
        steps = max(1, math.ceil(abs(delta) / .035))
        return all(clear_at(xy, yaw + delta*i/steps, .001) for i in range(steps + 1))

    return (clear_turn(start[:2], start[2], angle)
            and clear_at(start[:2], heading, distance)
            and clear_turn(end_xy, heading, math.remainder(target[2] - angle, math.tau)))


def inflated_parking_entry(global_grid, local_grid, map_pose, odom_pose, corners, map_goal, relative_goal):
    """Select the closest clear B entry in a NavFn-blocked inflation cell."""
    cells, resolution, origin = global_grid
    x, y = (math.floor((value - base) / resolution) for value, base in zip(map_goal[:2], origin))
    if not (0 <= x < cells.shape[1] and 0 <= y < cells.shape[0] and cells[y, x] == 253):
        return None
    dx, dy, yaw = relative_goal
    if math.hypot(dx, dy) > .50 or abs(yaw) > .35:
        return None
    map_corners = move_footprint(corners, odom_pose, map_pose)
    for millimeters in range(0, 41, 5):
        setback = millimeters / 1000.
        entry = (dx - setback * math.cos(yaw), dy - setback * math.sin(yaw), yaw)
        if entry[0] <= 0 or abs(math.atan2(entry[1], entry[0])) > .40:
            continue
        if (clear_parking_entry(*global_grid, map_corners, map_pose, entry)
                and clear_parking_entry(*local_grid, corners, odom_pose, entry)):
            return entry, setback
    return None


def straight_progress(start, pose, signed_distance):
    """Return signed forward travel inside a bounded straight parking corridor."""
    if not (all(map(math.isfinite, (*start, *pose, signed_distance)))
            and -.12 <= signed_distance <= .50 and signed_distance != 0.):
        raise ValueError('Invalid straight parking leg')
    dx, dy = pose[0] - start[0], pose[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    along, cross = dx*c + dy*s, -dx*s + dy*c
    progress = along if signed_distance > 0. else -along
    if (abs(cross) > .025 or abs(math.remainder(pose[2] - start[2], math.tau)) > .10
            or not -.01 <= progress <= abs(signed_distance) + .025):
        raise RuntimeError('Wheel odometry left the straight parking corridor')
    return along


def clear_forward_footprint(grid, resolution, origin_xy, corners, heading, distance):
    """Check the swept rectangular parking footprint against complete occupied/unknown cells."""
    import numpy as np

    polygon = np.asarray(corners, dtype=float)
    if (polygon.shape != (4, 2) or not np.isfinite(polygon).all()
            or not 0 < resolution < .1 or not 0 < distance <= .50 or not math.isfinite(heading)):
        return False
    forward = np.array((math.cos(heading), math.sin(heading)))
    swept = np.vstack([polygon, polygon + distance * forward])
    lo = np.floor((swept.min(axis=0) - origin_xy) / resolution).astype(int)
    hi = np.floor((swept.max(axis=0) - origin_xy) / resolution).astype(int)
    if min(lo) < 0 or hi[0] >= grid.shape[1] or hi[1] >= grid.shape[0]:
        return False
    iy, ix = np.nonzero(grid[lo[1]:hi[1]+1, lo[0]:hi[0]+1] >= 254)
    centers = origin_xy + (lo + np.column_stack((ix, iy)) + .5) * resolution
    overlaps = np.ones(ix.size, dtype=bool)
    # Separating axes of the swept convex polygon and an axis-aligned cell.
    edges = np.vstack((np.roll(polygon, -1, axis=0) - polygon, forward))
    normals = np.column_stack((-edges[:, 1], edges[:, 0]))
    for axis in np.vstack((np.eye(2), normals)):
        span = swept @ axis
        radius = resolution * np.abs(axis).sum() / 2
        point = centers @ axis
        overlaps &= (point >= span.min() - radius) & (point <= span.max() + radius)
    return not overlaps.any()
