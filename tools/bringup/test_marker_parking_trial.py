"""Geometry used by the four parking trials without robot hardware."""

import math

import pytest

from marker_parking_trial import relative_pose, route_points, trial_target
from pickup_marker import compose


def test_marker_target_and_equal_weight_fusion():
    marker = (1., -.2, math.pi)
    assert trial_target(marker) == pytest.approx((.82, -.2, 0.))
    assert trial_target(marker, (.72, -.1, .1)) == pytest.approx((.77, -.15, .05))
    with pytest.raises(ValueError):
        trial_target(marker, (.4, -.1, .1))


def test_direct_and_rectangular_paths_have_the_same_endpoint():
    target = (.73, -.22, .12)
    direct = route_points(target, False)
    corner, end = route_points(target, True)
    assert end == direct[-1]
    assert sum(a*(b-a) for a, b in zip(corner, end)) == pytest.approx(0.)
    origin = (3., 2., 1.6)
    assert relative_pose(origin, compose(origin, target)) == pytest.approx(target)
