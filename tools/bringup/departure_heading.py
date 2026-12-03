"""Calculate the outgoing heading from a map-frame planner polyline."""

import math


def departure_heading(points, position, lookahead=.25):
    """Point from the robot toward the path at the given arc length in metres."""
    if not math.isfinite(lookahead) or lookahead <= 0:
        raise ValueError('Invalid departure lookahead')
    path = iter(points)
    first = next(path, None)
    if (first is None or not all(map(math.isfinite, (*position, *first)))
            or math.dist(position, first) > .10):
        raise ValueError('Departure path does not start at the robot')
    target = previous = first
    remaining = lookahead
    for point in path:
        if not all(map(math.isfinite, point)):
            raise ValueError('Invalid departure path coordinate')
        length = math.dist(previous, point)
        if length >= remaining:
            ratio = remaining / length
            target = tuple(a + ratio * (b - a) for a, b in zip(previous, point))
            break
        remaining -= length
        target = previous = point
    if target == first or math.dist(position, target) < .05:
        raise ValueError('Departure path has no usable forward direction')
    return math.atan2(target[1] - position[1], target[0] - position[0])
