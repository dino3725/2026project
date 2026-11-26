"""Keep the elevated AirPods trial limited to the screened approach."""

import json

from moveit_msgs.msg import MoveItErrorCodes
import pytest

from airpod_alignment import high_approach_position_ready, joint_limit_headroom_deg
from airpod_alignment import lateral_joint_goal
from airpod_alignment import yaw_delta_for_lateral_shift
from airpod_alignment import planned_endpoint_matches_target
import run_airpod_reviewed_trial as trial


def test_approach_only_requires_40_mm_screened_gap(tmp_path, monkeypatch):
    """A safe elevated leg can run alone; a marginal correction cannot."""
    (tmp_path / 'airpod_trial_manifest.json').write_text(json.dumps({
        'plan_sha256': 'plan', 'geometry_sha256': 'geometry',
        'model_sha256': 'model'}))
    names = list(trial.MeasurementControl.JOINT_NAMES)
    points = [dict(positions=[0.] * 4, velocities=[0.] * 4,
                   accelerations=[0.] * 4,
                   time_from_start=dict(sec=sec, nanosec=0))
              for sec in (0, 1)]
    raw = dict(targets_m=dict(approach=[.23, 0., .18]),
               approach=dict(code=MoveItErrorCodes.SUCCESS,
                             trajectory=dict(joint_names=names, points=points)))
    geometry = dict(approach=dict(min_scanned_mm=dict(support=55., case=46.),
                                  max_robot_motion_between_samples_bound_mm=5.))

    def content(path, digest):
        if digest == 'model':
            return b'<robot/>'
        return json.dumps(raw if digest == 'plan' else geometry).encode()

    monkeypatch.setattr(trial, 'verified_bytes', content)
    targets, legs, _ = trial.load_review(tmp_path, approach_only=True)
    assert targets['approach'] == [.23, 0., .18]
    assert list(legs) == ['approach']
    geometry['approach']['min_scanned_mm']['case'] = 44.
    with pytest.raises(ValueError, match='approach: path or clearance'):
        trial.load_review(tmp_path, approach_only=True)


def test_small_right_shift_changes_yaw_without_large_forward_motion():
    """At the observed range, one negative Y step moves right about 5 mm."""
    import math

    x, y = .231, .006
    angle = yaw_delta_for_lateral_shift(x, y, -.005)
    radius = math.hypot(x, y)
    new_y = radius * math.sin(math.atan2(y, x) + angle)
    new_x = radius * math.cos(math.atan2(y, x) + angle)
    assert -.006 < new_y - y < -.004
    assert abs(new_x - x) < .001
    with pytest.raises(ValueError):
        yaw_delta_for_lateral_shift(x, y, -.02)


def test_high_pose_stops_before_unreliable_small_correction():
    """Avoid another command after a 3.8 mm, 0.82 degree settled pose."""
    decision = dict(reason='correct', model_error_mm=3.8,
                    max_joint_error_deg=.82)
    assert high_approach_position_ready(decision)
    assert not high_approach_position_ready(
        dict(decision, model_error_mm=5.1))
    assert not high_approach_position_ready(
        dict(decision, max_joint_error_deg=1.01))


def test_lateral_goal_preserves_last_commanded_loaded_joints():
    """Do not reset the gravity-loaded axes to their sagged measurements."""
    reference = [.021, .731, -.921, .963]
    sagged = [.022, .796, -.89, .97]
    goal = lateral_joint_goal(reference, .232, .006, -.005)
    assert goal[0] < reference[0]
    assert goal[1:].tolist() == reference[1:]
    assert goal[1:].tolist() != sagged[1:]


def test_clipped_elbow_endpoint_is_rejected_before_execution():
    """MoveIt success must not hide the -54 degree elbow limit."""
    target = [.0068, .785, -.9766, .991]
    clipped = [.0068, .785, -.94248, .991]
    assert not planned_endpoint_matches_target(clipped, target)
    assert planned_endpoint_matches_target(target, target)


def test_joint_limit_margin_rejects_50_degree_high_pose():
    """The observed 50 degree solution leaves no elbow correction room."""
    limits = [[-2., 2.], [-2., 2.], [-.94248, 1.], [-2., 2.]]
    near_limit = [.004, .815, -.941, .999]
    alternative = [.004, .697, -.665, .752]
    assert joint_limit_headroom_deg(near_limit, limits) < 5.
    assert joint_limit_headroom_deg(alternative, limits) > 5.
