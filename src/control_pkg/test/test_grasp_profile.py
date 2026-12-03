"""Verify object-specific grasp targets and audit routing without motion."""

from pathlib import Path
from threading import RLock
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

from control_pkg.grasp_profile import GraspProfile, profile_contact
from control_pkg.grasp_profile import profile_tool_target


@pytest.fixture
def profiles():
    """Load the same dimensions and placement rules used at runtime."""
    config_path = Path(__file__).resolve().parents[1] / 'config/control.yaml'
    config = yaml.safe_load(config_path.read_text())['control_node']['ros__parameters']
    return {
        target: GraspProfile(
            profile['shape'], *profile['width_depth_height_m'],
            profile['grasp_height_ratio'],
            profile.get('tool_target_z_offset_m', 0.0))
        for target, profile in config['grasp_profiles'].items()
    }


@pytest.mark.parametrize('target, surface, expected', [
    ('coke', (.2, .1, .15), (.2212, .1159, .1973)),
    ('tissue', (.2, .1, .12), (.2196, .1147, .1468)),
    ('vaseline', (.2, .1, .1), (.217, .1, .098)),
    ('airpod', (.2, .1, .092), (.2, .1, .0876)),
])
def test_profile_uses_shape_and_box_height(profiles, target, surface, expected):
    """The same visible position can require different offsets and heights."""
    point = profile_contact(profiles[target], surface, (0, -.05), .07, .01)
    assert point == pytest.approx(expected, abs=0.00005)


def test_only_tissue_tool_target_is_raised(profiles):
    """The trial lifts the tool origin while preserving the object contact."""
    tissue_contact = profile_contact(
        profiles['tissue'], (.266, .001, .135), (0, -.05), .07, .01)
    tissue_tool = profile_tool_target(profiles['tissue'], tissue_contact)
    assert tissue_contact[2] == pytest.approx(.1468)
    assert tissue_tool == pytest.approx(
        (tissue_contact[0], tissue_contact[1], .1768))
    for target in ('coke', 'vaseline', 'airpod'):
        contact = (.2, .1, .1)
        assert profile_tool_target(profiles[target], contact) == contact


def test_tool_target_offset_rejects_out_of_range():
    """A malformed offset cannot silently create an extreme tool target."""
    with pytest.raises(ValueError, match='Tool target Z offset'):
        GraspProfile('cylinder', .049, .049, .096, .8, .06)


@pytest.mark.parametrize('target, surface, camera', [
    ('coke', (.2, .1, .07), (0, 0)),
    ('coke', (.2, .1, .15), (.2, .1)),
    ('coke', (float('nan'), .1, .15), (0, 0)),
    ('airpod', (.2, .1, .07), (0, 0)),
    ('vaseline', (.2, .1, .10), (.21, 0)),
])
def test_incompatible_observation_rejected(profiles, target, surface, camera):
    """Reject support, degenerate rays, and observations outside the model."""
    with pytest.raises(ValueError):
        profile_contact(profiles[target], surface, camera, .07, .01)


@pytest.mark.parametrize('surface_z', [.092, .07])
def test_profile_audit_logs_targets_but_does_not_pick(profiles, surface_z):
    """Recognition audit compares targets and returns directly to HOME."""
    from control_pkg.control_node import ControlNode
    from control_pkg.task_state import TaskState

    support = SimpleNamespace(
        transform=SimpleNamespace(translation=SimpleNamespace(z=-.01)))
    result = SimpleNamespace(x=.2, y=.1, z=surface_z)
    logger = Mock()
    node = SimpleNamespace(
        coke_reach_trial=False,
        _lock=RLock(),
        _send_joint_pose=Mock(), _sleep_cancelable=Mock(), _set_state=Mock(),
        _find_object=Mock(return_value=result), _finish_task=Mock(),
        _ensure_active=Mock(), _send_cartesian_pose=Mock(), _send_gripper=Mock(),
        _add_xyz=ControlNode._add_xyz, recognition_pose=object(), home_pose=object(),
        recognition_settle=.5, pick_enabled=False, grasp_target_mode='profile',
        grasp_profiles=profiles, current_target_class='airpod',
        tf_buffer=SimpleNamespace(lookup_transform=Mock(return_value=support)),
        base_frame='base_link', grasp_support_frame='base_footprint',
        grasp_support_height=.08, grasp_top_tolerance=.01,
        pregrasp_offset=(0, 0, .05), pick_calibration=(.02, 0, 0),
        get_logger=Mock(return_value=logger),
    )
    node._profile_pick_targets = MethodType(ControlNode._profile_pick_targets, node)

    node._observe_and_close = ControlNode._observe_and_close.__get__(node)
    ControlNode._recognition_pick_sequence(node, 1)

    assert node._set_state.call_args.args == (TaskState.RETURN_HOME, 1)
    assert node._send_joint_pose.call_args.args == (node.home_pose, 1, 'HOME')
    if surface_z == .092:
        assert 'profile_pick=' in logger.info.call_args.args[0]
    else:
        assert 'rejected target' in logger.warn.call_args_list[0].args[0]
    node._send_cartesian_pose.assert_not_called()
    node._send_gripper.assert_not_called()


def test_stationary_coke_preview_requires_both_legs_and_preserves_height():
    from control_pkg.control_node import ControlNode

    def preview(point, op, label, *, plan_only, start_joints=None):
        assert plan_only
        if label == 'TRIAL_APPROACH':
            return [0.] * 4
        assert start_joints == [0.] * 4
        if point[0] > .291:
            raise RuntimeError('MoveIt TRIAL_PICK failed: error=99999')

    node = SimpleNamespace(_send_cartesian_pose=preview, get_logger=Mock())
    contact, approach = ControlNode._preview_coke_approach(
        node, (.30, 0., .197), (.30, 0., .254), 1)
    assert contact == pytest.approx((.29, 0., .197))
    assert approach == pytest.approx((.27, 0., .254))
