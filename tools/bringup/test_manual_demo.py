"""Exercise the operator-assisted one-take flow without sending hardware goals."""

from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock

from control_pkg.task_state import TaskState, manual_drive_allowed
from eated_interfaces.msg import RobotCommand
import pytest
from sensor_msgs.msg import Joy

from eated_auto import stages
from manual_demo import ManualDemoControl


def button(index=None, forward=0.):
    buttons = [0] * 8
    if index is not None:
        buttons[index] = 1
    return Joy(axes=[0., forward], buttons=buttons)


@pytest.fixture
def robot():
    node = object.__new__(ManualDemoControl)
    node.__dict__.update(
        _lock=RLock(), state=TaskState.IDLE, _joy_disconnected=False, _previous_buttons=[],
        _publish_target=Mock(), _publish_command_status=Mock(), _set_manual_drive=Mock(),
        _begin_recognition=Mock(), _start_operation=Mock(), _publish_zero_velocity=Mock(),
        _operation_id=1, _stop_event=SimpleNamespace(is_set=lambda: False),
        get_logger=Mock(), parked=Mock(return_value=True), _ensure_active=Mock(),
        recognition_button_index=0, release_button_index=1, home_button_index=2,
        emergency_button_index=3,
        _set_state=lambda s, *args: setattr(node, 'state', s))
    return node


def test_voice_lb_and_a_are_separate_steps(robot):
    robot.joy_callback(button(0))
    robot._begin_recognition.assert_not_called()
    robot.joy_callback(button())
    robot.command_callback(RobotCommand(action='fetch', target_class='vaseline'))
    assert robot.state == TaskState.IDLE
    fetch = RobotCommand(action='fetch', target_class='coke')
    robot.command_callback(fetch)
    assert manual_drive_allowed(robot.state)
    assert robot.current_target_class == 'coke'
    robot.command_callback(fetch)
    assert robot._publish_command_status.call_args.args[0] is False
    robot._begin_recognition.assert_not_called()
    robot.joy_callback(button(4))
    assert robot.state == TaskState.OBSERVE_BOX
    robot._start_operation.assert_called_once_with(robot._observe_box)
    robot.box_client = Mock()
    robot._wait_future = Mock(return_value=SimpleNamespace(success=True, message='24'))
    robot._observe_box(1)
    assert robot.state == TaskState.MANUAL_TO_PICKUP
    robot.get_logger().info.assert_called_with('촬영 | 콜라 확인: 상자 B')
    robot.joy_callback(button())
    robot.joy_callback(button(0))
    robot.joy_callback(button(0))
    robot._begin_recognition.assert_called_once_with('coke')


def test_task_buttons_require_stop_and_y_has_priority(robot):
    robot.state = TaskState.MANUAL_TO_PICKUP
    robot.parked.return_value = False
    robot.joy_callback(button(0))
    robot.joy_callback(button(4))
    robot._begin_recognition.assert_not_called()
    robot._start_operation.assert_not_called()
    robot._handle_emergency_stop = Mock()
    both = button(3)
    both.buttons[0] = 1
    robot.joy_callback(both)
    robot._handle_emergency_stop.assert_called_once()
    robot._begin_recognition.assert_not_called()


def test_interrupted_observation_cannot_restore_manual_authority(robot):
    robot.state = TaskState.OBSERVE_BOX
    robot.box_client = Mock()
    def interrupted(*args):
        robot._operation_id += 1
        robot.state = TaskState.ERROR
        return SimpleNamespace(success=True, message='24')
    robot._wait_future = interrupted
    robot._observe_box(1)
    robot._set_manual_drive.assert_not_called()
    assert robot.state == TaskState.ERROR


def test_release_only_after_parking_and_existing_home_flow(robot):
    robot.state = TaskState.DRIVE_TO_PLACE
    robot.parked.return_value = False
    robot.joy_callback(button(1))
    robot._start_operation.assert_not_called()
    robot.parked.return_value = True
    robot.joy_callback(button())
    robot.joy_callback(button(1))
    robot._start_operation.assert_called_once_with(robot._release_sequence)
    assert robot.state == TaskState.PLACING


def test_manual_demo_stage_wires_wheels_through_mux_without_nav2():
    cmds = dict(stages(manual_demo=True))
    assert 'mux' in cmds and 'navigation' not in cmds and 'mapping' not in cmds
    assert '/cmd_vel:=/navigation/pickup_stop' in cmds['control']
    assert '/cmd_vel:=/navigation/joystick' in cmds['joystick']
    assert '/cmd_vel_out:=/cmd_vel' in cmds['mux']
