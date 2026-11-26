"""Small, bounded lateral adjustment at a held AirPods approach pose."""

from math import atan2, isfinite

import numpy as np


def yaw_delta_for_lateral_shift(x_m, y_m, shift_y_m):
    """Return the yaw change for a small base-frame Y shift at fixed radius."""
    if (not all(isfinite(value) for value in (x_m, y_m, shift_y_m))
            or x_m <= .1 or abs(shift_y_m) > .01):
        raise ValueError('Invalid lateral alignment request')
    return atan2(y_m + shift_y_m, x_m) - atan2(y_m, x_m)


def high_approach_position_ready(decision):
    """Stop chasing subdegree joints once model position is within 5 mm."""
    return (decision.get('model_error_mm', float('inf')) <= 5.
            and decision.get('max_joint_error_deg', float('inf')) <= 1.)


def lateral_joint_goal(reference, x_m, y_m, shift_y_m):
    """Change yaw while keeping the last commanded gravity-loaded axes."""
    target = np.asarray(reference, dtype=float).copy()
    if target.shape != (4,) or not np.isfinite(target).all():
        raise ValueError('Invalid approach joint reference')
    target[0] += yaw_delta_for_lateral_shift(x_m, y_m, shift_y_m)
    return target


def planned_endpoint_matches_target(positions, target, tolerance_deg=.3):
    """Reject a MoveIt path ending at a clipped joint limit."""
    endpoint = np.asarray(positions, dtype=float)
    wanted = np.asarray(target, dtype=float)
    return (endpoint.shape == wanted.shape == (4,)
            and np.isfinite([endpoint, wanted]).all()
            and np.max(abs(endpoint - wanted)) <= np.deg2rad(tolerance_deg))


def joint_limit_headroom_deg(positions, limits):
    """Return the smallest remaining angular travel to any joint limit."""
    joints = np.asarray(positions, dtype=float)
    bounds = np.asarray(limits, dtype=float)
    if (joints.shape != (4,) or bounds.shape != (4, 2)
            or not np.isfinite(joints).all() or not np.isfinite(bounds).all()):
        raise ValueError('Invalid joint limits')
    margins = np.minimum(joints - bounds[:, 0], bounds[:, 1] - joints)
    return float(np.rad2deg(np.min(margins)))
