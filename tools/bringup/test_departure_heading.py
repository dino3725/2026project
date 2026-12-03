"""Verify the departure bearing without ROS or hardware."""

import math

import pytest

from departure_heading import departure_heading


def test_heading_samples_the_initial_bend_by_arc_length():
    points = [(0., 0.), (0., 0.), (.1, 0.), (.1, .5), (2., 0.)]
    assert departure_heading(points, (0., 0.)) == pytest.approx(math.atan2(.15, .1))


def test_short_path_uses_endpoint():
    assert departure_heading([(0., 0.), (0., -.12)], (0., 0.)) == -math.pi / 2


@pytest.mark.parametrize('points', [[], [(0., 0.)], [(0., 0.), (.01, 0.)],
                                    [(1., 0.), (2., 0.)], [(0., 0.), (math.nan, 0.)]])
def test_unusable_heading_is_rejected(points):
    with pytest.raises(ValueError):
        departure_heading(points, (0., 0.))
