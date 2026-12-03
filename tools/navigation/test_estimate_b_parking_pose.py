"""Exercise the taught-scan transform with an off-center, rotated base."""

from pathlib import Path

import numpy as np
import pytest

from estimate_b_parking_pose import match, reference_tree, rotation


def test_taught_b_scan_recovers_signed_offset_and_heading():
    path = Path(__file__).resolve().parents[2] / 'maps/lab_remap_01_pickup_b_scans.npz'
    with np.load(path, allow_pickle=False) as data:
        teach = data['scan1']
    shift = np.array([-.16, .05])
    yaw = -.18
    now = (teach - shift) @ rotation(yaw)
    x, y, heading, score = match(now, reference_tree(teach), [-.15, .04, -.13])
    assert (x, y, heading) == pytest.approx((*shift, yaw), abs=.002)
    assert score < .002


def test_match_rejects_insufficient_surroundings():
    points = np.zeros((12, 2))
    with pytest.raises(ValueError, match='Insufficient'):
        match(points, None, [0., 0., 0.])
