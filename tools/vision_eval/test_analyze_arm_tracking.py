"""Regression tests for arm tracking analysis and trial offset selection."""

import numpy as np

from analyze_arm_tracking import candidates, feedback_target, pose_summaries
from analyze_arm_tracking import next_tracking_target, repeatability


class LinearChain:
    """Use a deterministic FK stand-in to verify the reference selection."""

    def forward(self, joints):
        result = np.tile(np.eye(4), (len(joints), 1, 1))
        result[:, :3, 3] = joints[:, :3]
        return result


def test_compensated_target_is_compared_to_nominal_pose():
    """A corrected controller reference is distinct from the desired physical pose."""
    phase = '01_approach'
    target = [0.010, 0.0, 0.0, 0.0]
    actual = [0.002, 0.0, 0.0, 0.0]
    rows = [dict(phase=phase, kind='requested', t=0, target=target, nominal=[0.0] * 4),
            dict(phase=phase, kind='hold_start', t=1),
            dict(phase=phase, kind='hold_end', t=5)]
    rows += [dict(phase=phase, kind='controller', t=t, desired=target,
                  actual=actual, names=['joint1', 'joint2', 'joint3', 'joint4'])
             for t in np.r_[np.linspace(1, 2, 6), np.linspace(4, 5, 6)]]
    summary, = pose_summaries(rows, LinearChain())
    assert summary['model_error_mm'] == 2.0
    assert np.isclose(summary['tracking_error_deg'][0], np.rad2deg(-0.008))
    assert candidates([summary, summary]) == {}


def test_only_repeatable_stationary_joints_get_bounded_offsets():
    """Reject route-sensitive or drifting axes, and cap repeatable corrections."""
    common = dict(pose='approach', desired_rad=[0.0] * 4, nominal_rad=[0.0] * 4)
    rows = [dict(common, tracking_error_deg=[4.2, 0.5, 1.1, 0.7], drift_deg=[0.0] * 4),
            dict(common, tracking_error_deg=[4.3, 1.3, 1.1, -0.6],
                 drift_deg=[0.0, 0.0, 0.5, 0.0])]
    assert np.allclose(np.rad2deg(candidates(rows)['approach']), [-3.0, 0.0, 0.0, 0.0])


def test_feedback_correction_requires_a_settled_observation_and_small_residual():
    """Correct the latest residual once, with no command for excessive error."""
    nominal = np.deg2rad([0, 39, -18, 24])
    sampled = nominal + np.deg2rad([0.1, 1.2, 2.0, 0.3])
    assert np.allclose(np.rad2deg(feedback_target(nominal, [sampled] * 8)),
                       [0, 37.8, -20, 24])
    assert feedback_target(nominal, [sampled] * 5 + [nominal]) is None
    assert feedback_target(nominal, [nominal + np.deg2rad([0, 4, 0, 0])] * 8) is None


def test_iterative_target_adds_to_previous_command_and_bounds_total_offset():
    """Keep the accumulated correction when the next pose still has a residual."""
    nominal = np.zeros(4)
    first = next_tracking_target(nominal, nominal, [[0.02, 0, 0, 0]] * 8, LinearChain())
    assert np.allclose(first['target'], [-0.02, 0, 0, 0])
    second = next_tracking_target(
        nominal, first['target'], [[0.012, 0, 0, 0]] * 8, LinearChain(), first)
    assert np.allclose(second['target'], [-0.032, 0, 0, 0])
    capped = next_tracking_target(
        nominal, [-0.05, 0, 0, 0], [[0.01, 0, 0, 0]] * 8, LinearChain(), second)
    assert capped['reason'] == 'correction_limit'


def test_iterative_target_stops_at_tolerance_or_when_error_worsens():
    """Require renewed feedback and a meaningful improvement before sending more."""
    nominal = np.zeros(4)
    before = next_tracking_target(nominal, nominal, [[0.01, 0, 0, 0]] * 8, LinearChain())
    worsened = next_tracking_target(
        nominal, before['target'], [[0.02, 0, 0, 0]] * 8, LinearChain(), before)
    assert worsened['reason'] == 'insufficient_improvement'
    assert worsened['target'] is None
    assert next_tracking_target(nominal, nominal, [], LinearChain())['target'] is None
    done = next_tracking_target(
        nominal, before['target'], [[0.002, 0, 0, 0]] * 8, LinearChain(), before)
    assert done['reason'] == 'within_tolerance'


def test_repeatability_requires_both_thresholds_and_five_measured_trials():
    """A different start has a separate gate, and missing data cannot pass."""
    row = dict(phase='01_cargo', previous_pose='home', before_model_error_mm=7.0,
               after_model_error_mm=6.0, after_max_joint_error_deg=0.5)
    rows = [row] * 4 + [dict(row, after_max_joint_error_deg=0.51)]
    rows += [dict(row, previous_pose='approach')]
    assert repeatability(rows)['home_to_cargo']['eligible']
    assert not repeatability(rows)['approach_to_cargo']['eligible']
    rows[0] = dict(row, after_model_error_mm=None)
    assert not repeatability(rows)['home_to_cargo']['eligible']
