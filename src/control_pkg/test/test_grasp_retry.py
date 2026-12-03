"""Exercise the real pick retry and its gripper result gates without robot motion."""

import threading
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from control_pkg.control_node import ActionOutcomeUnknown, ControlNode, EmptyGrasp
from control_pkg.control_node import OperationCancelled
from control_pkg.task_state import TaskState
import pytest


def controller(close_results):
    """Bind the actual pick sequence and supply simulated ROS action results."""
    node = object.__new__(ControlNode)
    node.__dict__.update(
        _lock=threading.RLock(), _ensure_active=Mock(), _set_state=Mock(), _finish_task=Mock(),
        _fail_operation=Mock(), get_logger=Mock(), _sleep_cancelable=Mock(),
        _on_cargo_ready=Mock(),
        _send_joint_pose=Mock(), recognition_pose=[0.] * 4, cargo_pose=[.1] * 4,
        recognition_settle=.5, pick_enabled=True, grasp_target_mode='profile',
        _find_object=Mock(side_effect=[SimpleNamespace(x=x, y=0., z=.15) for x in (.25, .27)]),
        _profile_pick_targets=Mock(side_effect=lambda p, op: (p, (*p[:2], p[2] + .05))),
        _send_cartesian_pose=Mock(), _send_vertical_retreat=Mock(),
        retreat_offset=(0., 0., .15), gripper_open=.019, gripper_closed=-.010,
        grasp_position_threshold=-.008, gripper_client=object(), gripper_effort=.2,
        _send_goal=Mock(), _wait_for_server=Mock())
    queue = iter(close_results)
    opened = (GoalStatus.STATUS_SUCCEEDED, .019, True, False)

    def result(handle, operation, label):
        status, pos, reached, stalled = next(queue) if label == 'gripper CLOSE' else opened
        return SimpleNamespace(status=status, result=SimpleNamespace(
            reached_goal=reached, stalled=stalled, position=pos, effort=.2))

    def settled(operation, matches, label):
        value = -.010 if label == 'CLOSE' else .019
        assert matches(value)
        return value

    node._wait_result = Mock(side_effect=result)
    node._verify_finger_position = Mock(side_effect=settled)
    return node


EMPTY = (GoalStatus.STATUS_SUCCEEDED, -.002, True, False)
HELD = (GoalStatus.STATUS_ABORTED, .0038, False, True)


def test_empty_grasp_reobserves_and_uses_new_coordinates_then_delivers_once():
    node = controller([EMPTY, HELD])
    node._recognition_pick_sequence(3, recognition_ready=True)
    labels = [c.args[-1] for c in node._send_goal.call_args_list]
    assert labels == ['gripper OPEN', 'gripper CLOSE', 'gripper REOPEN',
                      'gripper OPEN', 'gripper CLOSE']
    picks = [c.args[0][0] for c in node._send_cartesian_pose.call_args_list if c.args[2] == 'PICK']
    assert picks == [.25, .27]
    assert [c.args[-1] for c in node._send_joint_pose.call_args_list] == ['RECOGNITION', 'CARGO']
    assert node._send_vertical_retreat.call_count == 2
    node._on_cargo_ready.assert_called_once_with(3)
    node._fail_operation.assert_not_called()


def test_two_empty_closes_request_home_after_empty_clearance_without_delivery():
    node = controller([EMPTY, EMPTY])
    node._recognition_pick_sequence(3)
    assert node._find_object.call_count == 2
    assert node._send_vertical_retreat.call_count == 2
    assert node._fail_operation.call_args.kwargs == {'auto_home': True}
    node._on_cargo_ready.assert_not_called()


@pytest.mark.parametrize('close_result', [
    (GoalStatus.STATUS_CANCELED, .003, False, True),
    (GoalStatus.STATUS_ABORTED, -.010, True, False),
    (GoalStatus.STATUS_SUCCEEDED, float('nan'), True, False),
    (GoalStatus.STATUS_ABORTED, -.009, False, True),
    (GoalStatus.STATUS_SUCCEEDED, .002, True, True),
])
def test_uncertain_grasp_never_reopens_or_retries(close_result):
    node = controller([close_result])
    node._recognition_pick_sequence(3)
    assert node._find_object.call_count == 1
    assert node._send_goal.call_count == 2
    node._send_vertical_retreat.assert_not_called()
    assert node._fail_operation.call_args.kwargs == {'auto_home': False}


@pytest.mark.parametrize('close_result', [EMPTY, HELD])
def test_lift_error_blocks_next_attempt_and_cargo(close_result):
    node = controller([close_result])
    node._send_vertical_retreat.side_effect = RuntimeError('insufficient rise')
    node._recognition_pick_sequence(3)
    assert node._find_object.call_count == 1
    node._on_cargo_ready.assert_not_called()
    assert node._fail_operation.call_args.kwargs == {'auto_home': False}


def test_stop_during_retry_clearance_cancels_the_whole_operation():
    node = controller([EMPTY])
    node._send_vertical_retreat.side_effect = OperationCancelled()
    node._recognition_pick_sequence(3)
    assert node._find_object.call_count == 1
    node._set_state.assert_called_with(TaskState.PICKING, 3)
    node._on_cargo_ready.assert_not_called()
    node._fail_operation.assert_not_called()


@pytest.mark.parametrize('mode,confirmed', [
    ('closed', True), ('not_closed', False), ('old', False),
    ('repeated', False), ('out_of_range', False),
])
def test_empty_requires_sustained_fresh_finger_feedback(monkeypatch, mode, confirmed):
    node = controller([EMPTY])
    elapsed = [0]
    start = 1_000_000_000
    node.arrival_max_age, node.arrival_stable, node.arrival_timeout = .5, .3, .8
    node._finger_sample = (start - 1, -.01)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        nanoseconds=start + elapsed[0]))
    monkeypatch.setattr('control_pkg.control_node.time.monotonic', lambda: elapsed[0] / 1e9)

    def tick(duration, operation):
        elapsed[0] += round(duration * 1e9)
        stamp = {'old': start - 1, 'repeated': start}.get(mode, start + elapsed[0])
        position = {'not_closed': .004, 'out_of_range': -.2}.get(mode, -.010)
        node._finger_sample = (stamp, position)

    node._sleep_cancelable.side_effect = tick
    del node._verify_finger_position
    with pytest.raises(EmptyGrasp if confirmed else ActionOutcomeUnknown):
        node._send_gripper(node.gripper_closed, 3, 'CLOSE', accept_stall=True)


def test_target_lost_on_reobservation_does_not_reuse_last_target():
    node = controller([EMPTY])
    node._find_object.side_effect = [SimpleNamespace(x=.25, y=0., z=.15),
                                     RuntimeError('object no longer visible')]
    node._recognition_pick_sequence(3)
    assert node._find_object.call_count == 2
    assert [c.args[-1] for c in node._send_cartesian_pose.call_args_list] == ['PREGRASP', 'PICK']
    node._on_cargo_ready.assert_not_called()
    assert 'no longer visible' in node._fail_operation.call_args.args[1]


def test_reopening_not_confirmed_blocks_motion():
    node = controller([EMPTY])
    node._verify_finger_position.side_effect = [-.010, ActionOutcomeUnknown('not open')]
    node._recognition_pick_sequence(3)
    node._send_vertical_retreat.assert_not_called()
    assert node._find_object.call_count == 1
    assert node._fail_operation.call_args.kwargs == {'auto_home': False}
