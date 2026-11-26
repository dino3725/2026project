"""Check the handoff from Nav2 to pick without moving the robot."""

from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from control_pkg.control_node import ControlNode
from control_pkg.task_state import TaskState
import pytest

from pickup_control import PickupControl
import pickup_control


@pytest.mark.parametrize('status, stationary, allowed', [
    (GoalStatus.STATUS_SUCCEEDED, True, True),
    (GoalStatus.STATUS_ABORTED, True, False),
    (GoalStatus.STATUS_SUCCEEDED, False, False),
])
def test_waypoint_handoff(monkeypatch, status, stationary, allowed):
    """Only hand off to Pick or release after a successful and stationary arrival."""
    monkeypatch.setattr(pickup_control, 'time',
                        SimpleNamespace(monotonic=Mock(side_effect=[10., 10., 14., 14.])))
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        _lock=RLock(), _set_state=Mock(), _wait_for_server=Mock(),
        _sleep_cancelable=Mock(), _ensure_active=Mock(), _require_pose=Mock(),
        _check_drive=Mock(return_value=(0., 0., 0.)), _map_pose=Mock(return_value=(1., 2., 0.5)),
        get_logger=Mock(),
        _send_goal=Mock(), _wait_result=Mock(return_value=SimpleNamespace(status=status)),
        _lock_navigation=Mock(), _fail_operation=Mock(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=Time)),
        navigator=object(), waiting=(0., 0., 0.), pickup=(1., 2., 0.5), tree='test.xml',
        stopped_since=9.0, odom_at=14.0 if stationary else 8.0,
    )
    robot._recognition_pick_sequence(7)
    robot._send_goal.assert_called_once()
    assert robot._send_goal.call_args.args[1].pose.pose.position.x == 1.
    robot._set_state.assert_any_call(TaskState.DRIVE_TO_PICKUP, 7)
    if allowed:
        robot._set_state.assert_called_with(TaskState.MOVE_TO_RECOGNITION, 7)
        pick.assert_called_once_with(7)
    else:
        pick.assert_not_called()
        robot._set_state.assert_called_once()
        robot._fail_operation.assert_called_once()
        assert robot._fail_operation.call_args.kwargs['auto_home'] is False
        if status == GoalStatus.STATUS_SUCCEEDED:
            assert 'stationary wheels' in robot._fail_operation.call_args.args[1]
