"""Test saved-map laser matching calculations without ROS."""

import math

import numpy as np

from estimate_waiting_pose import pose_score, scan_points


def test_scan_points_filters_invalid_ranges():
    """Keep finite obstacle returns and reject an unusable scan."""
    ranges = [1.0] * 50 + [float('nan'), 9.0, 0.01]
    points = scan_points(ranges, 0.0, 0.01)
    assert points.shape == (50, 2)


def test_pose_score_prefers_matching_wall():
    """Prefer endpoints placed on occupied pixels."""
    distance = np.ones((20, 20), dtype=float)
    distance[:, 10] = 0.0
    points = np.array([[1.0, offset] for offset in np.linspace(-0.3, 0.3, 50)])
    matching = pose_score((0.0, 0.0, 0.0), points, distance, 0.1, (0.0, -1.0))
    shifted = pose_score((0.4, 0.0, 0.0), points, distance, 0.1, (0.0, -1.0))
    assert math.isclose(matching, 0.0)
    assert shifted > matching
