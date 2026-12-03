"""Check stable waypoint capture without ROS or robot hardware."""

import math

import pytest

from capture_waiting_pose import summarize_poses


def test_stationary_pose_mean():
    """Average a stable stopped pose."""
    samples = [{'x': 1.0 + index * 0.0001, 'y': 2.0,
                'yaw': 0.2 + index * 0.0001} for index in range(20)]
    result = summarize_poses(samples)
    assert result['samples'] == 20
    assert abs(result['x'] - 1.00095) < 1e-6
    assert abs(result['yaw'] - 0.20095) < 1e-6


def test_yaw_wraparound():
    """Treat angles on opposite sides of pi as nearby headings."""
    samples = [{'x': 1.0, 'y': 2.0,
                'yaw': math.pi - 0.01 if index % 2 else -math.pi + 0.01}
               for index in range(20)]
    assert abs(summarize_poses(samples)['yaw']) > 3.1


def test_motion_or_too_few_samples_rejected():
    """Reject an unstable or incomplete parking capture."""
    samples = [{'x': index * 0.01, 'y': 0.0, 'yaw': 0.0}
               for index in range(20)]
    with pytest.raises(ValueError, match='not stable'):
        summarize_poses(samples)
    with pytest.raises(ValueError, match='At least ten'):
        summarize_poses(samples[:9])
    samples[0]['x'] = float('nan')
    with pytest.raises(ValueError, match='non-finite'):
        summarize_poses(samples)
