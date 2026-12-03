"""Check the handoff from Nav2 to pick without moving the robot."""

from threading import RLock
from types import SimpleNamespace
from unittest.mock import Mock, call

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time
from control_pkg.command_protocol import DEFAULT_SUPPORTED_TARGETS
from control_pkg.control_node import ControlNode
from control_pkg.task_state import TaskState
import pytest
import math

from pickup_control import PickupControl
import pickup_control


@pytest.mark.parametrize('count,success', [(2, False), (4, True)])
def test_empty_roundtrip_stops_on_failure_or_returns_to_waiting(count, success):
    robot = SimpleNamespace(
        waiting='w', observation='o', pickup='a', delivery='d', _lock=RLock(),
        roundtrip_pickup_b=False,
        _drive_to_waypoint=Mock(side_effect=[True] * (count - 1) + [success]),
        _set_state=Mock(), _set_manual_drive=Mock(), get_logger=Mock())
    PickupControl._empty_roundtrip_sequence(robot, 7)
    route = ['w', 'o', 'a', 'd', 'w']
    for i, leg in enumerate(robot._drive_to_waypoint.call_args_list):
        assert leg.args == (7, route[i], route[i + 1])
        assert leg.kwargs['carrying'] is False
        assert leg.kwargs.get('turn_before_departure', False) == (i >= 2)
    assert robot._drive_to_waypoint.call_count == count
    assert robot._set_manual_drive.called == success
    assert robot._set_state.called == success


def test_active_drive_still_stops_on_non_neutral_f710():
    """Record the triggering channels and cancel immediately."""
    robot = SimpleNamespace(driving=True, _handle_emergency_stop=Mock())
    joystick = SimpleNamespace(axes=[.15, 0.], buttons=[0, 0, 0, 1])
    PickupControl.joy_callback(robot, joystick)
    robot._handle_emergency_stop.assert_called_once_with(
        'F710 non-neutral sample: drive_axes=[0.15, 0.0], pressed_buttons=[3]')
    assert robot.joy_neutral_at == 0.


@pytest.mark.parametrize('leg_results', [(True, True, True), (False,), (True, False), (True, True, False)])
def test_standard_b_approach_requires_each_arrival(leg_results):
    """A failed first leg blocks the second, and both must finish to report success."""
    robot = SimpleNamespace(
        waiting=(0., 0., 0.), observation=(1., 0., 0.), pickup=(1., 1., 1.),
        b_view_comparison=False, marker_parking_trial=0, precision_b=False, navigation_check_b=False, start_at_observation=False, resume_b_parking=False,
        pickup_approach_tree='pickup_b_approach.xml', _finish_pickup_b_heading=Mock(),
        _drive_to_waypoint=Mock(side_effect=leg_results), _lock=RLock(),
        _localize_stopped=Mock(side_effect=[(.90, .89, 1.), (1., 1., 1.), (1., 1., 1.)]),
        _check_drive=Mock(return_value=(.90, .89, 1.)), _report_waypoint_stop=Mock(),
        _set_state=Mock(), get_logger=Mock(),
    )
    robot._arrive_pickup_b = lambda op: PickupControl._arrive_pickup_b(robot, op)
    PickupControl._check_route_b_sequence(robot, 5)
    calls = robot._drive_to_waypoint.call_args_list
    assert len(calls) == len(leg_results)
    assert calls[0].args == (5, robot.waiting, robot.observation)
    assert calls[0].kwargs['waypoint_label'] == 'observation'
    if len(calls) >= 2:
        assert calls[1].args[:2] == (5, robot.observation)
        assert calls[1].args[2] == pytest.approx(
            (1. - .10*math.cos(1.), 1. - .10*math.sin(1.), 1.))
        assert calls[1].kwargs['behavior_tree'] == robot.pickup_approach_tree
        assert calls[1].kwargs['position_only'] is True
    assert all(not call.kwargs['carrying'] for call in calls)
    if len(calls) == 3:
        assert calls[2].args == (5, (.90, .89, 1.), robot.pickup)
    if all(leg_results):
        robot._finish_pickup_b_heading.assert_called_once_with(5)
        robot._set_state.assert_called_once_with(TaskState.IDLE, 5)
    else:
        robot._finish_pickup_b_heading.assert_not_called()
        robot._set_state.assert_not_called()


def test_b_heading_uses_registered_base_action_and_checks_final_pose():
    """Only report B after the registered turn and the final pose check."""
    robot = SimpleNamespace(
        pickup=(4.141, 2.869, 1.609), spinner=object(), _lock=RLock(),
        _ensure_active=Mock(), _check_drive=Mock(return_value=(4.10, 2.86, .209)),
        _wait_for_server=Mock(), _execute_base_action=Mock(),
        _map_pose=Mock(return_value=(4.10, 2.86, 1.60)), _require_pose=Mock(),
        _report_waypoint_stop=Mock(),
    )
    PickupControl._finish_pickup_b_heading(robot, 5)
    client, goal, operation, label, timeout = robot._execute_base_action.call_args.args
    assert client is robot.spinner and operation == 5 and label == 'pickup B heading'
    assert goal.target_yaw == pytest.approx(1.4)
    assert 0 < goal.time_allowance.sec < timeout
    robot._require_pose.assert_called_with((4.10, 2.86, 1.60), robot.pickup, .10, .18)


def test_b_heading_failure_does_not_report_completed_route():
    """Keep heading aborts on the same operation failure path as drive aborts."""
    robot = SimpleNamespace(
        waiting=(0., 0., 0.), observation=(1., 0., 0.), pickup=(1., 1., 1.),
        b_view_comparison=False, marker_parking_trial=0, precision_b=False, navigation_check_b=False, start_at_observation=False, resume_b_parking=False,
        pickup_approach_tree='pickup_b_approach.xml',
        _drive_to_waypoint=Mock(return_value=True),
        _localize_stopped=Mock(return_value=(1., 1., 1.)), _report_waypoint_stop=Mock(),
        _finish_pickup_b_heading=Mock(side_effect=RuntimeError('spin aborted')),
        _set_state=Mock(), _fail_operation=Mock(),
    )
    robot._arrive_pickup_b = lambda op: PickupControl._arrive_pickup_b(robot, op)
    PickupControl._check_route_b_sequence(robot, 5)
    robot._set_state.assert_not_called()
    robot._fail_operation.assert_called_once_with(
        5, 'Pickup B localization/arrival failed: spin aborted', auto_home=False)


@pytest.mark.parametrize('status, odom_samples, allowed', [
    (GoalStatus.STATUS_SUCCEEDED, (10.01, 10.34), True),
    (GoalStatus.STATUS_ABORTED, (10.01,), False),
    (GoalStatus.STATUS_SUCCEEDED, (8.,), False),
    (GoalStatus.STATUS_SUCCEEDED, (9.99,), False),
    (GoalStatus.STATUS_SUCCEEDED, (10.01,), False),
])
@pytest.mark.parametrize('carrying', [False, True])
def test_waypoint_handoff(monkeypatch, status, odom_samples, allowed, carrying):
    """Only hand off to Pick or release after a successful and stationary arrival."""
    monkeypatch.setattr(pickup_control, 'time',
                        SimpleNamespace(monotonic=Mock(side_effect=[10., 10., 10.02, 10.35, 13.5])))
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        _lock=RLock(), _set_state=Mock(), _wait_for_server=Mock(),
        _sleep_cancelable=Mock(), _ensure_active=Mock(), _require_pose=Mock(),
        _check_drive=Mock(return_value=(0., 0., 0.)), _map_pose=Mock(return_value=(1., 2., 0.5)),
        get_logger=Mock(),
        _send_goal=Mock(), _wait_result=Mock(return_value=SimpleNamespace(status=status)),
        _lock_navigation=Mock(), _fail_operation=Mock(), _turn_for_departure=Mock(),
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=Time)),
        navigator=object(), waiting=(0., 0., 0.), pickup=(1., 2., 0.5), tree='test.xml',
        auto_delivery=carrying, delivery=(2., 3., 1.0),
        auto_pickup_b=False, b_marker_pick=False, marker=None, aligned_pickup=None, observe_boxes=False,
        stopped_since=9.0, odom_at=odom_samples[0],
    )
    def update_odometry(duration, operation_id):
        if duration == .05:
            robot.odom_at = odom_samples[-1]

    robot._sleep_cancelable.side_effect = update_odometry
    if carrying:
        robot._on_cargo_ready(7)
        drive_state = TaskState.DRIVE_TO_DELIVERY
        arrived_state = TaskState.DRIVE_TO_PLACE
    else:
        robot._recognition_pick_sequence(7)
        drive_state = TaskState.DRIVE_TO_PICKUP
        arrived_state = TaskState.MOVE_TO_RECOGNITION
    assert robot._turn_for_departure.called == carrying
    robot._send_goal.assert_called_once()
    assert robot._send_goal.call_args.args[1].pose.pose.position.x == (2. if carrying else 1.)
    robot._set_state.assert_any_call(drive_state, 7)
    if allowed:
        robot._set_state.assert_called_with(arrived_state, 7)
        if carrying:
            pick.assert_not_called()
        else:
            pick.assert_called_once_with(7)
    else:
        pick.assert_not_called()
        robot._set_state.assert_called_once()
        robot._fail_operation.assert_called_once()
        assert robot._fail_operation.call_args.kwargs['auto_home'] is False
        if status == GoalStatus.STATUS_SUCCEEDED:
            assert 'stationary wheels' in robot._fail_operation.call_args.args[1]


def test_empty_roundtrip_b_requires_b_heading_before_departure():
    robot = SimpleNamespace(
        waiting='w', observation='o', pickup='b', delivery='d', _lock=RLock(),
        roundtrip_pickup_b=True, _drive_to_waypoint=Mock(return_value=True),
        _arrive_pickup_b=Mock(return_value=True), _set_state=Mock(), _set_manual_drive=Mock(),
        get_logger=Mock())
    PickupControl._empty_roundtrip_sequence(robot, 7)
    robot._arrive_pickup_b.assert_called_once_with(7)
    assert robot._drive_to_waypoint.call_args_list[1].args == (7, 'b', 'd')
    assert robot._drive_to_waypoint.call_args_list[1].kwargs['turn_before_departure']


@pytest.mark.parametrize('initial_yaw,turn', [(0., 0.), (1.57, -1.57), (-3.13, 3.13)])
def test_departure_uses_plan_and_registered_spin(initial_yaw, turn):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    path = Path()
    path.header.frame_id = 'map'
    for x in (0., .5):
        pose = PoseStamped()
        pose.pose.position.x = x
        path.poses.append(pose)
    start = (0., 0., initial_yaw)
    robot = SimpleNamespace(
        path_planner=object(), spinner=object(), _wait_for_server=Mock(),
        _wait_result=Mock(return_value=SimpleNamespace(status=4, result=SimpleNamespace(path=path))),
        _send_goal=Mock(), _execute_base_action=Mock(), _ensure_active=Mock(),
        _check_drive=Mock(side_effect=[start, (0., 0., 0.)]),
        get_logger=Mock())
    robot._require_pose = lambda *args: PickupControl._require_pose(robot, *args)
    PickupControl._turn_for_departure(robot, 7, PoseStamped(), start, 'delivery')
    assert robot._send_goal.call_args.args[0] is robot.path_planner
    if turn:
        client, goal, op, *_ = robot._execute_base_action.call_args.args
        assert client is robot.spinner and op == 7
        assert goal.target_yaw == pytest.approx(turn)
    else:
        robot._execute_base_action.assert_not_called()


@pytest.mark.parametrize('error', [RuntimeError('spin blocked'), pickup_control.OperationCancelled()])
def test_unsuccessful_turn_cannot_start_navigation(error):
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        navigator=object(), tree='test.xml', _lock=RLock(), _set_state=Mock(),
        _wait_for_server=Mock(), _sleep_cancelable=Mock(), _ensure_active=Mock(),
        _require_pose=Mock(), _check_drive=Mock(return_value=(0., 0., 0.)),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        stopped_since=0., _turn_for_departure=Mock(side_effect=error),
        _execute_base_action=Mock(), _fail_operation=Mock(), _lock_navigation=Mock())
    assert not robot._drive_to_waypoint(7, (0., 0., 0.), (0., 2., 0.), carrying=True,
                                        turn_before_departure=True)
    robot._execute_base_action.assert_not_called()
    robot._lock_navigation.assert_called()


@pytest.mark.parametrize('fault', ['planner abort', 'spin collision', 'heading mismatch',
                                   'position drift', 'cancelled'])
def test_departure_failure_never_sends_translation_goal(fault):
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path

    path = Path()
    path.header.frame_id = 'map'
    for x in (0., 1.):
        pose = PoseStamped()
        pose.pose.position.x = x
        path.poses.append(pose)
    start = (0., 0., 1.5)
    final = (.08, 0., 0.) if fault == 'position drift' else start
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        navigator=object(), spinner=object(), path_planner=object(), tree='test.xml',
        _lock=RLock(), _set_state=Mock(), _wait_for_server=Mock(), _sleep_cancelable=Mock(),
        _ensure_active=Mock(), _check_drive=Mock(side_effect=[start, start, final]),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        get_logger=Mock(), stopped_since=0., _send_goal=Mock(),
        _wait_result=Mock(return_value=SimpleNamespace(
            status=6 if fault == 'planner abort' else 4, result=SimpleNamespace(path=path))),
        _execute_base_action=Mock(), _fail_operation=Mock(), _lock_navigation=Mock())
    if fault == 'spin collision':
        robot._execute_base_action.side_effect = RuntimeError('Spin returned status 6')
    if fault == 'cancelled':
        robot._execute_base_action.side_effect = pickup_control.OperationCancelled()
    assert not robot._drive_to_waypoint(7, start, (1., 0., 0.), carrying=True,
                                        turn_before_departure=True)
    assert all(call.args[0] is robot.spinner for call in robot._execute_base_action.call_args_list)
    assert robot._execute_base_action.call_count == int(fault != 'planner abort')
    assert robot._fail_operation.called == (fault != 'cancelled')


@pytest.mark.parametrize('selected', [23, 24, None])
def test_fetch_routes_only_after_box_vote(monkeypatch, selected):
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        auto_pickup_b=False, observe_boxes=True, waiting='waiting', observation='obs', marker=object(),
        box_sites={23: ('a', 'ref_a'), 24: ('b', 'ref_b')}, _lock=RLock(),
        _ensure_active=Mock(), _drive_to_waypoint=Mock(return_value=True),
        _observe_box_at_stop=Mock(return_value=selected), _arrive_pickup_b=Mock(return_value=True),
        _marker_reference=Mock(return_value={'marker_in_base': (0.3, 0., 3.)}),
        _align_pickup=Mock(return_value=True), _set_state=Mock(), _fail_operation=Mock())
    if selected is None:
        robot._observe_box_at_stop.side_effect = RuntimeError('no consensus')
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)
    robot._recognition_pick_sequence(5)
    assert robot._drive_to_waypoint.call_args_list[0].args == (5, 'waiting', 'obs')
    if selected is None:
        assert robot._drive_to_waypoint.call_count == 1
        robot._align_pickup.assert_not_called()
        pick.assert_not_called()
    else:
        assert robot.marker_id == selected
        if selected == 24:
            robot._arrive_pickup_b.assert_called_once_with(5)
        else:
            assert robot._drive_to_waypoint.call_args.args == (5, 'obs', 'a')
        robot._align_pickup.assert_called_once()
        pick.assert_called_once_with(5, recognition_ready=True)


@pytest.mark.parametrize('residual,ok', [(.005, True), (.038, False)])
def test_one_base_correction_then_fresh_pick_observation(monkeypatch, residual, ok):
    target = (.27, .0, .15)
    observations = [SimpleNamespace(x=.31, y=0., z=.15),
                    SimpleNamespace(x=.27 + residual, y=0., z=.15)]
    monkeypatch.setattr(ControlNode, '_find_object', Mock(side_effect=observations))
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        observe_boxes=True, coke_alignment=(.025, .065, .04), recognition_settle=.5,
        _marker_reference=Mock(return_value={'coke_surface_in_base': target}), get_logger=Mock(),
        _map_pose=Mock(return_value=(1., 1., 0.)), _require_pose=Mock(), pickup=[1., 1., 0.],
        home_pose=[0]*4, recognition_pose=[1]*4, _move_marker_arm=Mock(), _set_state=Mock(),
        _sleep_cancelable=Mock(), _drive_to_waypoint=Mock(return_value=True))
    if ok:
        assert robot._find_object(7) is observations[1]
    else:
        with pytest.raises(RuntimeError, match='still outside'):
            robot._find_object(7)
    assert robot._drive_to_waypoint.call_count == 1
    assert robot._drive_to_waypoint.call_args.args[2] == pytest.approx((1.04, 1., 0.))
    assert robot._drive_to_waypoint.call_args.kwargs == dict(alignment=True, carrying=False)
    assert [call.args[-1] for call in robot._move_marker_arm.call_args_list] == ['HOME', 'RECOGNITION']


@pytest.mark.parametrize('second', ['24', 'No consensus: []'])
def test_observation_retries_from_existing_pose_and_folds_before_drive(second):
    inconclusive = SimpleNamespace(success=False, message='No consensus: []')
    final = SimpleNamespace(success=second == '24', message=second)
    robot = SimpleNamespace(
        auto_pickup_b=False, b_view_comparison=False, supervised_a_roundtrip=False,
        box_clients={'coke': Mock()}, _wait_future=Mock(side_effect=[inconclusive, final]),
        _sleep_cancelable=Mock(), _ensure_active=Mock(), get_logger=Mock(),
        _move_marker_arm=Mock(), recognition_settle=.5, marker_view_pose='view', home_pose='home')
    if final.success:
        assert PickupControl._observe_box_at_stop(robot, 2) == 24
    else:
        with pytest.raises(RuntimeError, match='Could not identify the coke box'):
            PickupControl._observe_box_at_stop(robot, 2)
    assert [call.args[0] for call in robot._move_marker_arm.call_args_list] == ['view', 'home']


@pytest.mark.parametrize('direction', [(0., .06), (-.06, 0.), (.06, 0.)])
def test_local_alignment_turns_and_only_drives_forward(direction):
    import math

    pose = [0., 0., 0.]
    actual = []
    node = SimpleNamespace(_check_drive=lambda: tuple(pose), _require_pose=Mock(),
                           _wait_for_server=Mock(), spinner=object(), advance=object())

    def execute(client, goal, op, label, timeout, alignment_origin):
        assert alignment_origin == (0., 0., 0.)
        if client is node.spinner:
            pose[2] += goal.target_yaw
        else:
            assert client is node.advance and goal.target.x > 0 and goal.speed > 0
            actual.append(goal.target.x)
            pose[0] += goal.target.x * math.cos(pose[2])
            pose[1] += goal.target.x * math.sin(pose[2])

    node._execute_base_action = execute
    goal = (*direction, 0.)
    PickupControl._align_base(node, 5, tuple(pose), goal)
    assert actual == pytest.approx([.06])
    assert pose == pytest.approx(goal, abs=.000001)


@pytest.mark.parametrize('arrived', [False, True])
@pytest.mark.parametrize('marker_pick,supervised', [(False, False), (True, False), (True, True)])
def test_real_handoff_finishes_only_after_return_to_waiting(arrived, marker_pick, supervised):
    robot = object.__new__(PickupControl)
    robot.auto_delivery, robot.delivery, robot.waiting = True, 'del', 'wait'
    robot.tree = 'short_trial.xml'
    robot.b_marker_pick = marker_pick
    robot.supervised_a_roundtrip = supervised
    robot._set_route_footprint = Mock()
    robot._drive_to_waypoint = Mock(return_value=arrived)
    robot._finish_task = Mock()
    robot._after_release_home(4)
    departure = {'turn_before_departure': True}
    if marker_pick:
        departure = {'behavior_tree': 'waiting_return.xml' if supervised else 'observation_transit.xml',
                     'position_only': supervised}
    robot._drive_to_waypoint.assert_called_once_with(
        4, 'del', 'wait', carrying=False, waypoint_label='waiting', **departure)
    assert robot._finish_task.called == arrived
    assert robot._set_route_footprint.called == marker_pick


def test_reference_status_reports_both_missing_files(tmp_path):
    node = object.__new__(PickupControl)
    node.box_sites = {23: ((), tmp_path/'a.json'), 24: ((), tmp_path/'b.json')}
    reply = node.check_pickup_references(None, SimpleNamespace())
    assert not reply.success and '23 (a.json)' in reply.message and '24 (b.json)' in reply.message

def test_b_staging_or_map_success_does_not_substitute_for_final_scan():
    robot = SimpleNamespace(
        observation=(3.39, 2.07, 1.60), precision_b=False, navigation_check_b=False, resume_b_parking=False, pickup=(3.580114, 2.808877, 1.614272),
        pickup_approach_tree='pickup_b_approach.xml', _drive_to_waypoint=Mock(return_value=True),
        _localize_stopped=Mock(return_value=(3.48896, 2.64467, 1.611)),
        _check_drive=Mock(return_value=(3.48896, 2.64467, 1.611)),
        _finish_pickup_b_heading=Mock(), _fail_operation=Mock(), _report_waypoint_stop=Mock())
    assert not PickupControl._arrive_pickup_b(robot, 4)
    assert robot._drive_to_waypoint.call_count == 3
    robot._finish_pickup_b_heading.assert_not_called()
    robot._fail_operation.assert_called_once()


def test_verified_observation_start_skips_drive_to_observation():
    node = SimpleNamespace(b_view_comparison=False, marker_parking_trial=0, start_at_observation=True, _arrive_pickup_b=Mock(return_value=True),
                           _drive_to_waypoint=Mock(), _lock=RLock(), _set_state=Mock(),
                           get_logger=Mock())
    PickupControl._check_route_b_sequence(node, 8)
    node._drive_to_waypoint.assert_not_called()
    node._arrive_pickup_b.assert_called_once_with(8)
    node._set_state.assert_called_once_with(TaskState.IDLE, 8)


def test_b_parking_uses_cancelable_actions_and_reobserves_before_completion():
    node = SimpleNamespace(
        marker_pick_site='b', scan_turn_pub=None,
        pickup=(0., 0., 0.), _lock=RLock(), spinner=object(), advance=object(),
        _localize_stopped=Mock(side_effect=[(-.30, 0., -.2), (-.03, 0., 0.)]),
        _parking_odom=Mock(side_effect=[(0., 0., -.2), (0., 0., 0.)]),
        _report_waypoint_stop=Mock(), _wait_for_server=Mock(), get_logger=Mock(),
        _check_parked_drive=Mock(return_value=(-.15, 0., 0.)), _execute_base_action=Mock())
    node._parking_motion = lambda *args: PickupControl._parking_motion(node, *args)
    assert PickupControl._dock_pickup_b(node, 9)
    spin, advance = node._execute_base_action.call_args_list
    assert spin.args[0] is node.spinner and spin.args[1].target_yaw == pytest.approx(.2)
    assert advance.args[0] is node.advance and advance.args[1].target.x == pytest.approx(.075)
    assert spin.args[2] == advance.args[2] == 9
    assert node._localize_stopped.call_count == 2


def test_b_parking_propagates_aborted_motion_without_another_goal():
    node = SimpleNamespace(
        marker_pick_site='b', scan_turn_pub=None,
        pickup=(0., 0., 0.), _lock=RLock(), advance=object(),
        _localize_stopped=Mock(return_value=(-.15, 0., 0.)), _report_waypoint_stop=Mock(),
        _wait_for_server=Mock(), get_logger=Mock(), _check_parked_drive=Mock(),
        _execute_base_action=Mock(side_effect=RuntimeError('collision ahead')))
    node._parking_motion = lambda *args: PickupControl._parking_motion(node, *args)
    with pytest.raises(RuntimeError, match='collision ahead'):
        PickupControl._dock_pickup_b(node, 5)
    assert node.alignment_origin is None
    node._localize_stopped.assert_called_once_with(5)


def test_startup_waits_for_feedback_before_sending_first_home(monkeypatch):
    now = [100.]
    robot = SimpleNamespace(_joint_received_at=0., _ensure_active=Mock(), _fail_operation=Mock())
    # Use a real subclass instance for the super() dispatch.
    node = object.__new__(PickupControl)
    node.__dict__.update(vars(robot))
    def tick(duration, operation_id):
        now[0] += duration
        if now[0] > 100.2:
            node._joint_received_at = now[0]
    node._sleep_cancelable = tick
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: now[0])
    send_home = Mock()
    monkeypatch.setattr(ControlNode, '_startup_home_sequence', send_home)
    PickupControl._startup_home_sequence(node, 3)
    send_home.assert_called_once_with(3)
    assert now[0] >= 101.2
    node._fail_operation.assert_not_called()


@pytest.mark.parametrize('blocker', ['fresh', 'timeout', 'joystick', 'motion'])
def test_parked_depth_wait_only_proceeds_with_fresh_data_and_locked_wheels(monkeypatch, blocker):
    now = [10.]
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: now[0])
    node = SimpleNamespace(marker_parking_trial=0, dock_depth=object(), driving=False, stopped_since=9.,
                           _manual_drive_enabled=False, _ensure_active=Mock())
    def sleep(duration, operation_id):
        now[0] += duration
        if blocker == 'motion':
            node.stopped_since = None
    node._sleep_cancelable = sleep
    stale = pickup_control.ParkingDepthStale('depth stale')
    if blocker == 'fresh':
        node._check_drive = Mock(side_effect=[stale, (0., 0., 0.)])
        assert PickupControl._check_parked_drive(node, 7) == (0., 0., 0.)
        assert node._check_drive.call_args_list == [call(max_depth_age=.35)] * 2
    else:
        node._check_drive = Mock(side_effect=RuntimeError('joystick') if blocker == 'joystick'
                                else stale)
        expected = {'timeout': 'depth stale', 'joystick': 'joystick', 'motion': 'stationary'}
        with pytest.raises(RuntimeError, match=expected[blocker]):
            PickupControl._check_parked_drive(node, 7)
        assert (now[0] >= 12.) == (blocker == 'timeout')


@pytest.mark.parametrize('observed,parked', [(24, True), (24, False), (23, False)])
def test_pick_b_requires_box_vote_and_precision_arrival(monkeypatch, observed, parked):
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        auto_pickup_b=True, resume_b_parking=False, observe_boxes=False, marker=None, waiting='waiting',
        observation='observation', _lock=RLock(), _ensure_active=Mock(), _set_state=Mock(),
        _drive_to_waypoint=Mock(return_value=True), _observe_box_at_stop=Mock(return_value=observed),
        _arrive_pickup_b=Mock(return_value=parked), _fail_operation=Mock())
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)
    robot._recognition_pick_sequence(8)
    robot._drive_to_waypoint.assert_called_once_with(
        8, 'waiting', 'observation', carrying=False, waypoint_label='observation')
    assert robot._arrive_pickup_b.called == (observed == 24)
    assert pick.called == (observed == 24 and parked)


def test_parking_leg_waits_for_next_cloud_even_when_previous_is_recent(monkeypatch):
    now = [10.]
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: now[0])
    node = SimpleNamespace(marker_parking_trial=0, dock_depth=SimpleNamespace(received=9.9), driving=False,
                           stopped_since=9., _manual_drive_enabled=False, _ensure_active=Mock(),
                           _check_drive=Mock(return_value=(0., 0., 0.)))

    def next_frame(duration, operation_id):
        now[0] += duration
        node.dock_depth.received = now[0]

    node._sleep_cancelable = Mock(side_effect=next_frame)
    assert PickupControl._check_parked_drive(node, 7, new_depth=True) == (0., 0., 0.)
    node._sleep_cancelable.assert_called_once_with(.05, 7)


@pytest.mark.parametrize('fault,parking,paused', [
    (pickup_control.ParkingDepthStale('late'), True, True),
    (pickup_control.ParkingDepthStale('late'), False, False),
    (RuntimeError('stale odometry'), True, False),
])
def test_depth_pause_is_exclusive_to_parking_cloud_loss(fault, parking, paused):
    node = object.__new__(PickupControl)
    goal = Mock()
    node.__dict__.update(
        _lock=RLock(), driving=True, permission=Mock(), _parking_goal=goal if parking else None,
        _depth_pause_at=None, _manual_drive_enabled=False, _check_drive=Mock(side_effect=fault),
        _publish_zero_velocity=Mock(), _handle_emergency_stop=Mock(), get_logger=Mock())
    node._base_safety_loop()
    if paused:
        assert node.driving is False and node._depth_pause_at is not None
        assert node.permission.publish.call_args.args[0].data is True
        node._publish_zero_velocity.assert_called()
        goal.cancel_goal_async.assert_called_once()
        node._handle_emergency_stop.assert_not_called()
    else:
        node._handle_emergency_stop.assert_called_once()
        goal.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('feedback,recovered', [
    ('fresh', True), ('single', False), ('moving', False), ('cancel', False)])
def test_parked_recovery_requires_two_new_clouds_and_stationary_odometry(
        monkeypatch, feedback, recovered):
    now = [10.]
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: now[0])
    node = SimpleNamespace(_lock=RLock(), driving=False, _manual_drive_enabled=False,
                           _ensure_active=Mock(), _check_drive=Mock(), stopped_since=10.,
                           odom_at=10., dock_depth=SimpleNamespace(received=9.8))

    def tick(duration, operation_id):
        now[0] += duration
        node.odom_at = now[0]
        node.dock_depth.received = 10.05 if feedback == 'single' else now[0]
        if feedback == 'moving':
            node.stopped_since = None
        if feedback == 'cancel':
            raise pickup_control.OperationCancelled()

    node._sleep_cancelable = tick
    if recovered:
        PickupControl._confirm_depth_recovery(node, 5, 10.)
        assert now[0] >= 10.35
    else:
        with pytest.raises(pickup_control.OperationCancelled if feedback == 'cancel' else RuntimeError):
            PickupControl._confirm_depth_recovery(node, 5, 10.)


def test_interrupted_parking_discards_remaining_legs_and_relocalizes(monkeypatch):
    target = (0., 0., 0.)
    node = SimpleNamespace(
        pickup=target, _localize_stopped=Mock(side_effect=[(-.2, .02, 0.), target]),
        _report_waypoint_stop=Mock(), _parking_motion=Mock(side_effect=pickup_control.ParkingReplan))
    monkeypatch.setattr(pickup_control, 'b_centerline_actions', Mock(side_effect=[
        (('spin', .3), ('advance', .09)), ()]))
    assert PickupControl._dock_pickup_b(node, 7)
    node._parking_motion.assert_called_once_with(7, 'spin', .3)
    assert node._localize_stopped.call_count == 2


@pytest.mark.parametrize('status', [GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED])
def test_depth_pause_only_replans_after_a_confirmed_terminal_result(status):
    node = object.__new__(PickupControl)
    goal = Mock()
    node.__dict__.update(_lock=RLock(), _ensure_active=Mock(), _check_drive=Mock(),
                         _depth_pause_at=None, _parking_goal=None, permission=Mock(),
                         _manual_drive_enabled=False, _publish_zero_velocity=Mock(),
                         _send_goal=Mock(return_value=goal), _confirm_depth_recovery=Mock(),
                         get_logger=Mock())

    def wait(handle, operation_id, label, timeout):
        assert handle is goal and node._parking_goal is goal
        node._check_drive.side_effect = pickup_control.ParkingDepthStale('gap')
        node._base_safety_loop()
        assert not node.driving
        return SimpleNamespace(status=status)

    node._wait_result = wait
    expected = pickup_control.ParkingReplan if status == GoalStatus.STATUS_CANCELED else RuntimeError
    with pytest.raises(expected):
        node._execute_base_action(object(), object(), 5, 'parking spin', 12., parking=True)
    assert node._confirm_depth_recovery.called == (status == GoalStatus.STATUS_CANCELED)
    assert node._parking_goal is None and node._depth_pause_at is None and not node.driving


@pytest.mark.parametrize('updated,stamp,accepted', [
    ((3.5437, 2.5099, .6599), 2, True),
    ((3.5437, 2.5099, .6599), 1, False),
    ((3.7, 2.5, .6599), 2, False),
    ((3.5437, 2.5099, .75), 2, False),
])
def test_stationary_amcl_update_is_bounded_before_new_map_match(updated, stamp, accepted):
    node = SimpleNamespace(refresh_amcl=Mock(), amcl_stamp_ns=1, _wait_future=Mock(),
                           _sleep_cancelable=Mock(), _check_parked_drive=Mock(return_value=updated))
    node._wait_future.side_effect = lambda *args: setattr(node, 'amcl_stamp_ns', stamp)
    stationary = Mock()
    prior = (3.5534, 2.5052, .5792)
    if accepted:
        assert PickupControl._refresh_staging_prior(node, 3, prior, stationary) == updated
    else:
        with pytest.raises(RuntimeError, match='fresh, bounded'):
            PickupControl._refresh_staging_prior(node, 3, prior, stationary)
    assert node.refresh_amcl.call_async.call_count == 5
    assert stationary.call_count == 6


@pytest.mark.parametrize('arrived', [True, False])
def test_parked_b_resume_requires_arrival_before_stationary_pick(monkeypatch, arrived):
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        auto_pickup_b=True, resume_b_parking=True, waiting='waiting', marker=None,
        parking_start='seed', _check_parked_drive=Mock(return_value='pose'), _require_pose=Mock(),
        _arrive_pickup_b=Mock(return_value=arrived), _lock=RLock(), _set_state=Mock(),
        _drive_to_waypoint=Mock(), _observe_box_at_stop=Mock())
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)
    robot._recognition_pick_sequence(8)
    robot._require_pose.assert_called_once_with('pose', 'seed', .07, .14)
    robot._drive_to_waypoint.assert_not_called()
    robot._observe_box_at_stop.assert_not_called()
    assert pick.called == arrived


@pytest.mark.parametrize('fresh_left,arrives', [(.002, True), (.032, False)])
def test_exhausted_reverse_reobserves_once_without_another_reverse(fresh_left, arrives):
    target = (0., 0., 0.)
    node = SimpleNamespace(
        pickup=target, resume_b_parking=True, get_logger=Mock(),
        _localize_stopped=Mock(side_effect=[
            (-.09, .032, 0.), (-.09, fresh_left, 0.), (-.036, .001, 0.)]),
        _report_waypoint_stop=Mock(), _parking_motion=Mock())
    if arrives:
        assert PickupControl._dock_pickup_b(node, 12)
        node._parking_motion.assert_called_once_with(12, 'advance', .045)
    else:
        with pytest.raises(pickup_control.CenterlineCorrectionUnavailable):
            PickupControl._dock_pickup_b(node, 12)
        node._parking_motion.assert_not_called()


@pytest.mark.parametrize('last_forward,arrives', [(-.053, True), (-.088, False)])
def test_final_straight_reserve_requires_progress(monkeypatch, last_forward, arrives):
    target = (0., 0., 0.)
    node = SimpleNamespace(
        pickup=target, auto_pickup_b=False, resume_b_parking=False, get_logger=Mock(),
        _localize_stopped=Mock(side_effect=[(-.2, 0., 0.)] * 22 + [
            (-.090, .001, 0.), (last_forward, .001, 0.), target]),
        _report_waypoint_stop=Mock(), _parking_motion=Mock(), _wait_for_final_clearance=Mock())
    monkeypatch.setattr(pickup_control, 'b_centerline_actions', lambda p, t:
                        (('advance', .04),) if p != target else ())
    if arrives:
        assert PickupControl._dock_pickup_b(node, 9)
        assert node._parking_motion.call_count == 24
    else:
        with pytest.raises(RuntimeError, match='correction limit'):
            PickupControl._dock_pickup_b(node, 9)
        assert node._parking_motion.call_count == 23


@pytest.mark.parametrize('pauses,passes', [
    ([True, True, True], False),
    ([True, False, True, False, True], True),
    ([True, False] * 4 + [True], False),
])
def test_only_recovered_intermittent_depth_gaps_can_continue(monkeypatch, pauses, passes):
    target = (0., 0., 0.)
    pose = (-.08, .001, 0.)
    node = SimpleNamespace(
        pickup=target, resume_b_parking=False,
        _localize_stopped=Mock(side_effect=[pose] * len(pauses) + [target]),
        _report_waypoint_stop=Mock(), _wait_for_final_clearance=Mock(), _parking_motion=Mock(side_effect=[
            pickup_control.ParkingReplan() if paused else None for paused in pauses]))
    if passes:
        assert PickupControl._dock_pickup_b(node, 9)
    else:
        with pytest.raises(RuntimeError, match='depth interruptions'):
            PickupControl._dock_pickup_b(node, 9)
    assert node._parking_motion.call_count == len(pauses)


@pytest.mark.parametrize('stream,passes', [('fresh', True), ('repeated', False), ('blocked', False)])
def test_final_advance_requires_two_clear_fresh_grids(monkeypatch, stream, passes):
    import numpy as np
    now = [100.]
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(now[0] * 1e9)))
    def stamp(t):
        ns = int(t * 1e9)
        return Time(sec=ns // 10**9, nanosec=ns % 10**9)
    cells = np.zeros((50, 50), dtype=np.uint8)
    if stream == 'blocked':
        cells[20, 25] = 254
    origin = SimpleNamespace(position=SimpleNamespace(x=-.5, y=-.5),
                             orientation=SimpleNamespace(w=1., x=0., y=0., z=0.))
    header = SimpleNamespace(frame_id='odom', stamp=stamp(now[0]))
    grid = SimpleNamespace(header=header, data=cells, metadata=SimpleNamespace(
        origin=origin, resolution=.025, size_x=50, size_y=50))
    corners = [SimpleNamespace(x=x, y=y) for x, y in [
        (.11, .26), (-.27, .26), (-.27, -.26), (.11, -.26)]]
    robot = SimpleNamespace(parking_grid=grid,
                            parking_polygon=SimpleNamespace(header=header, polygon=SimpleNamespace(points=corners)),
                            get_clock=lambda: clock, _check_parked_drive=Mock(),
                            _parking_odom=lambda: (0., 0., 0.))
    robot._clearance_sample = lambda *a, **kw: PickupControl._clearance_sample(robot, *a, **kw)
    robot._parking_cells = lambda *args: PickupControl._parking_cells(robot, *args)
    robot._parking_scene = lambda after: PickupControl._parking_scene(robot, after)

    def tick(dt, op):
        now[0] += dt
        header.stamp = stamp(now[0] if stream != 'repeated' else 100.05)
    robot._sleep_cancelable = tick
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: now[0])
    if passes:
        PickupControl._wait_for_final_clearance(robot, 9, .020)
    else:
        with pytest.raises(RuntimeError, match='not confirmed clear'):
            PickupControl._wait_for_final_clearance(robot, 9, .020)
    assert robot._check_parked_drive.call_count >= 3


def test_marker_trial_accepts_late_depth_but_not_stale_odometry(monkeypatch):
    """The trial retains wheel feedback and command ownership checks."""
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: 10.)
    node = SimpleNamespace(
        marker_parking_trial=1, dock_depth=SimpleNamespace(received=1.),
        joy_neutral_at=9.95, scan_at=9.95, odom_at=9.95, _joint_received_at=9.95,
        state=TaskState.DRIVE_TO_PICKUP, home_pose=[0.]*4, _current_joint_positions=[0.]*4,
        get_publishers_info_by_topic=Mock(return_value=[SimpleNamespace(node_name='twist_mux')]),
        get_subscriptions_info_by_topic=Mock(return_value=[
            SimpleNamespace(node_name='diff_drive_controller')]),
        _map_pose=Mock(return_value=(1., 2., 0.)), alignment_origin=None,
        _ensure_active=Mock(), driving=False, stopped_since=9., _manual_drive_enabled=False,
    )
    node._check_drive = lambda: PickupControl._check_drive(node)
    assert node._check_drive() == (1., 2., 0.)
    assert PickupControl._check_parked_drive(node, 1, new_depth=True) == (1., 2., 0.)
    # Normal 36 cm travel leaves the old 24 cm disk but agrees with wheel odometry.
    node.driving = True
    node.alignment_origin = (1., 2., 0.)
    node._straight_leg = ((0., 0., 0.), .36, [])
    node._check_straight_segment = Mock(return_value=.35)
    node._map_pose.return_value = (1.35, 2., 0.)
    assert node._check_drive() == (1.35, 2., 0.)
    node._map_pose.return_value = (1.35, 2.26, 0.)
    with pytest.raises(RuntimeError, match='allowed local area'):
        node._check_drive()
    node.odom_at = 8.
    with pytest.raises(RuntimeError, match='odometry'):
        node._check_drive()


@pytest.mark.parametrize('marker_shift,message', [
    (0., 'geometry disagrees'), (.02, 'marker moved'),
])
def test_a_borderline_stage_rechecks_without_driving(monkeypatch, marker_shift, message):
    import b_view_comparison as trial

    marker = (.50, 0., math.pi)
    node = Mock(voice_roundtrip=False, pickup=(.205, 0., 0.), auto_delivery=False)
    node._map_pose.return_value = node._check_parked_drive.return_value = (0., 0., 0.)
    readings = Mock(side_effect=[marker, (.50 + marker_shift, 0., math.pi)])
    monkeypatch.setattr(trial, 'observe', readings)
    with pytest.raises(RuntimeError, match=message):
        trial.marker_approach(node, 7, RuntimeError, 23, trial.A_MARKER_REFERENCE)
    node._refresh_staging_prior.assert_called_once()
    assert readings.call_count == 2
    node._parking_motion.assert_not_called()


@pytest.mark.parametrize('projected,odometric,saved,accepted', [
    (.33, .32, .20, True), (.33, .25, .20, False),
    (.20, .32, .20, False), (.33, .32, .18, False),
])
def test_a_two_view_check_requires_both_frames(monkeypatch, projected, odometric, saved, accepted):
    import b_view_comparison as trial

    node = Mock(voice_roundtrip=False, pickup=(saved, 0., 0.), auto_delivery=False)
    origin = (0., 0., 0.)
    node._map_pose.return_value = node._check_parked_drive.return_value = origin
    from itertools import chain, repeat
    node._parking_odom.side_effect = chain([origin, origin], repeat((.34, 0., 0.)))
    monkeypatch.setattr(trial, 'observe', Mock(return_value=(.50, 0., math.pi)))
    args = (node, 7, RuntimeError, 23, trial.A_MARKER_REFERENCE,
            ((projected, 0., 0.), (odometric, 0., 0.)))
    if accepted:
        trial.marker_approach(*args)
    else:
        with pytest.raises(RuntimeError, match='geometry disagrees'):
            trial.marker_approach(*args)
    node._parking_motion.assert_not_called()


def test_a_dec03_stop_replays_different_saved_and_sighted_goals():
    from marker_parking_trial import relative_pose
    from pickup_marker import correction

    # Parked data from 15:44. Wheel odometry at the first sighting was not recorded.
    robot = (3.0551347157, 2.3921844629, 1.6406466095)
    saved = (3.067397, 2.720645, 1.606989)
    sighted = (3.0186297208, 2.6913081932, 1.6845161444)
    marker = (.5146491430, .1043368343, -3.1084867855)
    target = correction(marker, (.16, 0., math.pi))
    saved_error = math.dist(target[:2], relative_pose(robot, saved)[:2])
    sighted_error = math.dist(target[:2], relative_pose(robot, sighted)[:2])
    assert saved_error == pytest.approx(.13707, abs=.00001)
    assert sighted_error == pytest.approx(.09933, abs=.00001)


def test_roundtrip_does_not_advance_if_independent_lidar_rejects_marker(monkeypatch):
    import b_view_comparison as trial

    node = Mock(voice_roundtrip=False, auto_delivery=True, pickup=(.17, 0., 0.))
    node._map_pose.return_value = (0., 0., 0.)
    node._localize_stopped.side_effect = RuntimeError('scan rejected')
    monkeypatch.setattr(trial, 'observe', Mock(return_value=(.50, 0., math.pi)))
    with pytest.raises(RuntimeError, match='scan rejected'):
        trial.marker_approach(node, 7, RuntimeError, 23, trial.A_MARKER_REFERENCE)
    assert node._localize_stopped.call_args.kwargs['marker_prior'] == pytest.approx((-.17, 0., 0.))
    node._parking_motion.assert_not_called()


def test_marker_pick_after_parking_uses_normal_recognition_and_locks_cargo():
    from b_view_comparison import observe_at_pickup
    from unittest.mock import patch

    node = SimpleNamespace(marker_pick_site='b', b_marker_pick=True, supervised_a_roundtrip=False,
                           auto_delivery=False, auto_pickup_b=False, _lock=RLock(),
                           _lock_navigation=Mock(), _publish_target=Mock(),
                           _set_state=Mock(), _ensure_active=Mock(), _set_manual_drive=Mock(),
                           get_logger=Mock())
    with patch('b_view_comparison.set_camera_depth') as depth, patch.object(
            ControlNode, '_recognition_pick_sequence') as pick:
        observe_at_pickup(node, 7)
        depth.assert_called_once_with(node, 7, True)
        pick.assert_called_once_with(node, 7)
    assert node.current_target_class == 'coke'
    node._set_state.assert_called_once_with(TaskState.MOVE_TO_RECOGNITION, 7)
    PickupControl._on_cargo_ready(node, 7)
    node._set_manual_drive.assert_called_once_with(False, force=True)


@pytest.mark.parametrize('arrived', [False, True])
def test_marker_roundtrip_enables_release_only_at_delivery(arrived):
    node = Mock(stop_after_backup=False, auto_delivery=True, b_marker_pick=True, auto_pickup_b=False, _lock=RLock(), tree='short_trial.xml',
                aligned_pickup=(1., 2., .3), delivery=(2., 1., -.2))
    node._drive_to_waypoint.return_value = arrived
    PickupControl._on_cargo_ready(node, 7)
    node._set_route_footprint.assert_called_once_with(7, carrying=True)
    node._back_away_from_pickup.assert_called_once_with(7, node.aligned_pickup)
    node._drive_to_waypoint.assert_called_once_with(
        7, node._back_away_from_pickup.return_value, node.delivery, carrying=True,
        behavior_tree='observation_transit.xml')
    assert (call(TaskState.DRIVE_TO_PLACE, 7) in node._set_state.call_args_list) == arrived
    if arrived:
        assert node._set_state.call_args == call(TaskState.DRIVE_TO_PLACE, 7)


@pytest.mark.parametrize('pause', [False, True])
def test_loaded_backup_uses_one_goal_or_only_the_remaining_distance(pause):
    node = Mock()
    start = (0., 0., 0.)
    poses = [start, start]
    if pause:
        poses.append((-.04, 0., 0.))
        node._parking_motion.side_effect = [pickup_control.ParkingReplan(), None]
    node._parking_odom.side_effect = poses + [(-.12, 0., 0.)]
    parked = PickupControl._back_away_from_pickup(node, 4, start)
    assert parked == node._check_parked_drive.return_value
    calls = [call(4, 'back_up', .12, continuous=True)]
    if pause:
        calls.append(call(4, 'back_up', pytest.approx(.08), continuous=True))
    assert node._parking_motion.call_args_list == calls


def test_loaded_backup_recovers_six_interruptions_without_repeating_travel():
    start = (0., 0., 0.)
    node = Mock(voice_roundtrip=True)
    node._parking_motion.side_effect = [pickup_control.ParkingReplan()] * 6 + [None]
    node._parking_odom.side_effect = [start] + [(-i*.01, 0., 0.) for i in range(7)] + [(-.12, 0., 0.)]
    PickupControl._back_away_from_pickup(node, 9, start)
    assert [c.args[2] for c in node._parking_motion.call_args_list] == pytest.approx(
        [.12, .11, .10, .09, .08, .07, .06])


@pytest.mark.parametrize('result', ['clear', 'blocked', 'interrupted', 'cancelled', 'no-grid'])
def test_voice_a_entry_reroutes_from_current_pose_without_replaying_staging(monkeypatch, result):
    import b_view_comparison as trial

    site, stage = (.3, 0., 0.), (0., 0., 0.)
    node = Mock(pickup=site, pickup_approach_tree='pickup.xml', supervised_a_roundtrip=False)
    node._check_parked_drive.return_value = node._parking_odom.return_value = stage
    node._parking_scene.return_value = None if result == 'no-grid' else (1, None, .025, (0., 0.), [])
    node._drive_to_waypoint.side_effect = [True, False]
    monkeypatch.setattr(trial, 'observe', Mock(side_effect=[trial.MarkerUnavailable(), (.46, 0., math.pi)]))
    monkeypatch.setattr(trial, 'clear_parking_entry', lambda *args: result != 'blocked')
    advance = Mock()
    monkeypatch.setattr(trial, 'drive_marker_entry', advance)
    if result == 'cancelled':
        advance.side_effect = trial.OperationCancelled()
        with pytest.raises(trial.OperationCancelled):
            trial.approach_registered_box(node, 3, pickup_control.ParkingReplan, 23)
        assert node._drive_to_waypoint.call_count == 1
        return
    if result == 'interrupted':
        def pause(*args, **kwargs):
            node._check_parked_drive.return_value = (.14, 0., 0.)
            raise pickup_control.ParkingReplan()
        advance.side_effect = pause
    assert trial.approach_registered_box(node, 3, pickup_control.ParkingReplan, 23) == (result == 'clear')
    assert node._drive_to_waypoint.call_args_list[0].args == (3, stage, stage)
    assert advance.call_count == int(result in ('clear', 'interrupted'))
    if result != 'clear':
        start = (.14, 0., 0.) if result == 'interrupted' else stage
        assert node._drive_to_waypoint.call_args_list[1].args == (3, start, site)


@pytest.mark.parametrize('result', ['arrived', 'replan', 'cancelled'])
def test_supervised_marker_entry_uses_map_goal_and_respects_cancellation(monkeypatch, result):
    import b_view_comparison as trial

    stage = (1., 2., math.pi / 2)
    site = (1., 2.30, math.pi / 2)
    node = Mock(pickup=site, pickup_approach_tree='pickup.xml', supervised_a_roundtrip=True)
    node._check_parked_drive.return_value = stage
    node._parking_odom.return_value = (0., 0., 0.)
    marker_result = {'arrived': True, 'replan': trial.StagingUnavailable(), 'cancelled': False}
    node._drive_to_waypoint.side_effect = [True, marker_result[result], True]
    monkeypatch.setattr(trial, 'observe', Mock(return_value=(.44, 0., math.pi)))
    assert trial.approach_registered_box(node, 3, pickup_control.ParkingReplan, 23) == (result != 'cancelled')
    node._parking_scene.assert_not_called()
    assert node._drive_to_waypoint.call_args_list[1].args[2] == pytest.approx((1., 2.28, math.pi / 2))
    assert node._drive_to_waypoint.call_count == (3 if result == 'replan' else 2)
    if result == 'replan':
        assert node._drive_to_waypoint.call_args.args[2] == site


def test_supervised_waiting_departure_does_not_recheck_registered_origin(monkeypatch):
    import b_view_comparison as trial

    node = Mock(supervised_a_roundtrip=True, marker_pick_site='a', start_at_observation=False,
                resume_a_final=False, view_stage_start=None, tree='short_trial.xml')
    node._drive_to_waypoint.return_value = False
    monkeypatch.setattr(trial, 'set_camera_depth', Mock())
    trial.run_comparison(node, 8, pickup_control.ParkingReplan)
    assert node._drive_to_waypoint.call_args.args == (8, None, node.observation)
    node._observe_box_at_stop.assert_not_called()


def test_a_entry_distinct_blocked_grids_trigger_replan_before_wheel_command():
    node = Mock(voice_roundtrip=True)
    node.get_clock().now().nanoseconds = 0
    node._clearance_sample.side_effect = [
        (1, False, []), (1, False, []), (2, True, []), (3, False, []), (4, False, [])]
    with pytest.raises(pickup_control.ParkingReplan):
        PickupControl._wait_for_final_clearance(node, 5, .1, reroute=True)
    assert node._clearance_sample.call_count == 5


@pytest.mark.parametrize('arrives', [True, False])
@pytest.mark.parametrize('marker', [23, 24])
def test_roundtrip_picks_only_after_selected_box_fallback_arrives(monkeypatch, arrives, marker):
    import b_view_comparison as trial

    sites = {23: ((.3, 0., 0.), None), 24: ((.3, .5, 0.), None)}
    node = Mock(voice_roundtrip=True, supervised_a_roundtrip=True, start_at_observation=True,
                resume_a_final=False, view_stage_start=None, box_sites=sites, _lock=RLock())
    node._select_box.side_effect = lambda marker_id: PickupControl._select_box(node, marker_id)
    node._observe_box_at_stop.return_value = marker
    node._check_parked_drive.return_value = (0., 0., 0.)
    node._drive_to_waypoint.side_effect = [trial.StagingUnavailable(), arrives]
    read = Mock(side_effect=trial.MarkerUnavailable())
    pick = Mock()
    monkeypatch.setattr(trial, 'observe', read)
    monkeypatch.setattr(trial, 'observe_at_pickup', pick)
    monkeypatch.setattr(trial, 'set_camera_depth', Mock())
    trial.run_comparison(node, 8, pickup_control.ParkingReplan)
    assert node._drive_to_waypoint.call_args_list[0].kwargs['optional_staging']
    assert node._drive_to_waypoint.call_args.args[2] == sites[marker][0]
    assert bool(pick.call_count) == arrives
    read.assert_called_once_with(node, 8, marker, retry=False)


@pytest.mark.parametrize('marker_visible', [True, False])
@pytest.mark.parametrize('outcome', ['arrived', 'cancelled', 'blocked', 'pose_error'])
def test_b_final_replans_with_footprint_after_navfn_abort(monkeypatch, marker_visible, outcome):
    import numpy as np
    import b_view_comparison as trial

    site, stage = (.30, 0., 0.), (0., 0., 0.)
    robot = Mock(supervised_a_roundtrip=True, pickup=site, pickup_approach_tree='pickup.xml')
    robot._parking_odom.return_value = stage
    robot._check_parked_drive.return_value = stage
    robot._drive_to_waypoint.side_effect = [True, trial.StagingUnavailable(), False]
    cells = np.full((80, 80), 253, dtype=np.uint8)
    if outcome == 'blocked':
        cells[:, 40] = 254  # Crossing this band would hit an occupied cell.
    grid = (1, cells, .025, (-.8, -.8))
    robot._parking_cells.return_value = grid
    corners = [(.115, .27), (-.28, .27), (-.28, -.27), (.115, -.27)]
    robot._parking_scene.return_value = (*grid, corners)
    read = Mock(return_value=trial.compose(site, trial.B_MARKER_REFERENCE))
    if not marker_visible:
        read.side_effect = trial.MarkerUnavailable()
    monkeypatch.setattr(trial, 'observe', read)

    def motion(node, op, marker_id, entry, heading, interrupted, *, reroute):
        assert node is robot and marker_id == 24 and op == 3 and reroute
        assert entry == pytest.approx(site)
        if outcome == 'cancelled':
            raise trial.OperationCancelled()
        if outcome == 'arrived':
            robot._check_parked_drive.return_value = site

    advance = Mock(side_effect=motion)
    monkeypatch.setattr(trial, 'drive_marker_entry', advance)
    if outcome == 'cancelled':
        with pytest.raises(trial.OperationCancelled):
            trial.approach_registered_box(robot, 3, pickup_control.ParkingReplan, 24)
        assert robot._drive_to_waypoint.call_count == 2
    else:
        assert trial.approach_registered_box(robot, 3, pickup_control.ParkingReplan, 24) == (outcome == 'arrived')
    assert advance.call_count == int(outcome != 'blocked')


@pytest.mark.parametrize('missing', ['local', 'global'])
def test_b_inflation_waits_for_both_costmaps(monkeypatch, missing):
    import b_view_comparison as trial

    node = Mock()
    node._check_parked_drive.return_value = node._parking_odom.return_value = (0., 0., 0.)
    node._parking_scene.return_value = None if missing == 'local' else Mock()
    node._parking_cells.return_value = None if missing == 'global' else Mock()
    advance = Mock()
    monkeypatch.setattr(trial, 'drive_marker_entry', advance)
    assert not trial.try_inflated_b_entry(node, 7, (.3, 0., 0.), pickup_control.ParkingReplan)
    advance.assert_not_called()


@pytest.mark.parametrize('status,error', [
    (GoalStatus.STATUS_ABORTED, pickup_control.StagingUnavailable),
    (GoalStatus.STATUS_CANCELED, RuntimeError),
])
def test_optional_staging_switches_route_only_after_nav2_abort(status, error):
    node = object.__new__(PickupControl)
    parked = (1., 2., .1)
    node.__dict__.update(_lock=RLock(), _wait_transit_pose=Mock(return_value=parked),
                         _send_goal=Mock(), _ensure_active=Mock(), _lock_navigation=Mock(),
                         _check_drive=Mock(), get_clock=Mock(), navigator=object(),
                         _wait_result=Mock(return_value=SimpleNamespace(status=status)))
    with pytest.raises(error):
        node._navigate_roundtrip(1, Mock(), 'A staging', 45., parked, .18, optional_staging=True)
    node._send_goal.assert_called_once()
    assert node._transit_handle is None and not node._awaiting_transit


@pytest.mark.parametrize('moving', [False, True])
def test_marker_pick_previews_fresh_profile_from_stopped_base(monkeypatch, moving):
    targets = ((.29, -.06, .197), (.29, -.06, .254))
    monkeypatch.setattr(ControlNode, '_profile_pick_targets', Mock(return_value=targets))
    monkeypatch.setattr(pickup_control.time, 'monotonic', lambda: 10.)
    node = Mock(spec=PickupControl, b_marker_pick=True, current_target_class='coke', _lock=RLock(),
                           _ensure_active=Mock(), driving=moving, _manual_drive_enabled=False,
                           stopped_since=9., odom_at=9.95, _preview_coke_approach=Mock())
    if moving:
        with pytest.raises(RuntimeError, match='parked base'):
            PickupControl._profile_pick_targets(node, (.27, -.055, .16), 7)
        node._preview_coke_approach.assert_not_called()
    else:
        result = PickupControl._profile_pick_targets(node, (.27, -.055, .16), 7)
        node._preview_coke_approach.assert_called_once_with(*targets, 7)
        assert result is node._preview_coke_approach.return_value


def test_live_scan_checks_swept_rear_corner_and_allows_clear_turn():
    import numpy as np
    from scan_guarded_turn import swept_scan_clear

    assert swept_scan_clear(np.array([[.8, .0], [-.5, .4]]), -.8)
    assert not swept_scan_clear(np.array([[0., -.25]]), .8)
    assert not swept_scan_clear(np.array([[-.305, .23]]), .8)


@pytest.mark.parametrize('target,enabled,supervised,expected', [
    (' coke ', True, False, True), ('coke', True, True, True),
    (' Vaseline ', True, True, True), ('vaseline', True, False, False),
    ('airpod', True, True, True), ('tissue', True, True, True),
    ('cup', True, True, False), ('coke', False, False, False),
])
def test_voice_roundtrip_claims_requested_target_only_in_idle(target, enabled, supervised, expected):
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        mapping_only=False, navigation_check_b=True, empty_roundtrip=False,
        voice_roundtrip=enabled, supervised_a_roundtrip=supervised, _lock=RLock(), state=TaskState.IDLE,
        box_clients={key: Mock() for key in (DEFAULT_SUPPORTED_TARGETS if supervised else ('coke',))},
        _publish_target=Mock(),
        waiting=(1., 2., .3), start_at_observation=False, assume_observation=False,
        view_stage_start=None, resume_b_parking=False, _check_drive=Mock(return_value=(1., 2., .3)),
        _require_pose=Mock(), stopped_since=0., _set_manual_drive=Mock(),
        _set_state=lambda state: setattr(robot, 'state', state),
        _start_operation=Mock(), _publish_command_status=Mock(),
    )
    message = SimpleNamespace(action='fetch', target_class=target)
    robot.command_callback(message)
    assert robot._publish_command_status.call_args.args[0] is expected
    if expected:
        robot._check_drive.assert_called_once()
        if supervised:
            robot._require_pose.assert_not_called()
        else:
            robot._require_pose.assert_called_once_with(robot.waiting, robot.waiting, .15, .20)
        robot._start_operation.assert_called_once_with(robot._check_route_b_sequence)
        assert robot.current_target_class == target.strip().lower()
        robot.command_callback(SimpleNamespace(action='fetch', target_class='coke'))
        assert robot._publish_command_status.call_args.args[0] is False
        assert robot._start_operation.call_count == 1
        assert robot.current_target_class == target.strip().lower()
    else:
        robot._start_operation.assert_not_called()


def test_requested_vaseline_from_box_service_to_pick(monkeypatch):
    import b_view_comparison as trial

    node = Mock(supervised_a_roundtrip=True, voice_roundtrip=True, current_target_class='vaseline',
                box_clients={'coke': Mock(), 'vaseline': Mock()}, b_marker_pick=True)
    node._wait_future.return_value = SimpleNamespace(success=True, message='23')
    assert PickupControl._observe_box_at_stop(node, 1) == 23
    node.box_clients['vaseline'].call_async.assert_called_once()
    node.box_clients['coke'].call_async.assert_not_called()
    monkeypatch.setattr(trial, 'set_camera_depth', Mock())
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)
    trial.observe_at_pickup(node, 1)
    pick.assert_called_once_with(node, 1)
    assert node.current_target_class == 'vaseline'


def test_roundtrip_selects_box_afresh_and_uses_its_marker_until_pick(monkeypatch):
    import b_view_comparison as trial

    node = object.__new__(PickupControl)
    a, b = (3.07, 2.72, 1.61), (3.58, 2.81, 1.61)
    node.__dict__.update(
        _lock=RLock(), _ensure_active=Mock(), supervised_a_roundtrip=True, voice_roundtrip=True,
        start_at_observation=False, view_stage_start=None, resume_a_final=False, marker_pick_site='a',
        auto_delivery=True, b_marker_pick=True, b_view_comparison=True, auto_pickup_b=False,
        waiting=(1.51, .18, 0.), observation=(3.39, 2.07, 1.60), pickup=a,
        box_sites={23: (a, None), 24: (b, None)}, box_clients={k: Mock() for k in DEFAULT_SUPPORTED_TARGETS},
        _wait_future=Mock(), _sleep_cancelable=Mock(), recognition_settle=.5, tree='short_trial.xml',
        pickup_approach_tree='pickup_b_approach.xml', _lock_navigation=Mock(), _publish_target=Mock(),
        _set_state=Mock(), get_logger=Mock())
    monkeypatch.setattr(trial, 'set_camera_depth', Mock())
    pick = Mock()
    monkeypatch.setattr(ControlNode, '_recognition_pick_sequence', pick)

    for target, marker, site, ref in [('vaseline', 24, b, trial.B_MARKER_REFERENCE),
                                      ('vaseline', 23, a, trial.A_MARKER_REFERENCE),
                                      ('coke', 24, b, trial.B_MARKER_REFERENCE),
                                      ('airpod', 23, a, trial.A_MARKER_REFERENCE),
                                      ('tissue', 24, b, trial.B_MARKER_REFERENCE)]:
        node.current_target_class = target
        current = node.waiting
        labels = []
        inconclusive = SimpleNamespace(success=False, message='No consensus: []')
        node._wait_future.side_effect = [inconclusive, SimpleNamespace(success=True, message=str(marker))]

        def drive(op, origin, goal, *, waypoint_label, behavior_tree, **kwargs):
            nonlocal current
            if waypoint_label == 'observation':
                assert behavior_tree == 'observation_transit.xml'
            else:
                assert node.box_clients[target].call_async.call_count == 2
                assert node.pickup == site
            labels.append(waypoint_label)
            current = goal
            return True

        def observe(robot, op, marker_id, *, retry):
            assert marker_id == marker
            return trial.compose(trial.relative_pose(current, site), ref)

        node._drive_to_waypoint = drive
        node._parking_odom = lambda: current
        node._check_parked_drive = lambda op: current
        node.box_clients[target].reset_mock()
        monkeypatch.setattr(trial, 'observe', observe)
        trial.run_comparison(node, 17, pickup_control.ParkingReplan)
        label = 'A' if marker == 23 else 'B'
        assert labels == ['observation', f'{label} staging', f'{label} marker parking']
        assert node.aligned_pickup == pytest.approx(site)
        assert node.marker_id == marker and node.current_target_class == target
        pick.assert_called_once_with(node, 17)
        pick.reset_mock()


def test_delayed_vaseline_departure_preserves_target_until_feedback():
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        voice_roundtrip=True, supervised_a_roundtrip=True, state=TaskState.IDLE,
        start_at_observation=False, waiting=(0., 0., 0.), assume_observation=False,
        empty_roundtrip=False, _lock=RLock(), _set_state=Mock(), _publish_target=Mock(),
        _check_drive=Mock(side_effect=pickup_control.FeedbackPending('waiting for odometry')),
        _set_manual_drive=Mock(), _start_operation=Mock(), _wait_transit_pose=Mock(),
        _check_route_b_sequence=Mock())
    accepted, _ = robot._start_checked_route('vaseline')
    assert accepted
    robot._start_operation.assert_called_once_with(robot._wait_for_route_start)
    robot._wait_for_route_start(2)
    robot._check_route_b_sequence.assert_called_once_with(2)
    assert robot.current_target_class == 'vaseline'


def test_waiting_return_accepts_opposite_yaw_after_stopped_feedback():
    node = object.__new__(PickupControl)
    goal = (1., 2., 0.)
    stopped = (1.04, 2., math.pi)
    node.__dict__.update(
        _lock=RLock(), voice_roundtrip=True, tree='short_trial.xml',
        _set_state=Mock(), _wait_for_server=Mock(), _sleep_cancelable=Mock(), navigator=Mock(),
        get_clock=Mock(), stopped_since=0., _ensure_active=Mock(), _lock_navigation=Mock(),
        _report_waypoint_stop=Mock(), _wait_transit_pose=Mock(return_value=stopped),
        _send_goal=Mock(), _wait_result=Mock(side_effect=[SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED)]),
        _check_drive=Mock(), _fail_operation=Mock())
    node.get_clock().now().to_msg.return_value = Time()
    assert node._drive_to_waypoint(1, stopped, goal, carrying=False, waypoint_label='waiting',
                                   behavior_tree='waiting_return.xml', position_only=True)
    node._send_goal.assert_called_once()
    assert node._wait_result.call_args.kwargs['timeout'] == 190.
    node._report_waypoint_stop.assert_called_once_with('waiting', stopped, goal)


def test_voice_stop_during_roundtrip_still_cancels():
    robot = SimpleNamespace(mapping_only=False, navigation_check_b=True, empty_roundtrip=False,
                            voice_roundtrip=True, marker_audit=False, auto_delivery=True,
                            marker=None, _lock=RLock(), supported_targets=['coke'],
                            _handle_emergency_stop=Mock(), _publish_command_status=Mock())
    # Use the real subclass so super() follows the ordinary stop command path.
    node = object.__new__(PickupControl)
    node.__dict__.update(vars(robot))
    node.command_callback(SimpleNamespace(action='stop', target_class='', transcript='멈춰'))
    node._handle_emergency_stop.assert_called_once_with(source='voice')


def test_transit_feedback_gap_locks_and_cancels_nav_goal_before_retry():
    node = object.__new__(PickupControl)
    goal = Mock()
    node.__dict__.update(_lock=RLock(), permission=Mock(), driving=True,
                         _transit_handle=goal, _manual_drive_enabled=False,
                         _check_drive=Mock(side_effect=pickup_control.FeedbackPending('late map')),
                         _handle_emergency_stop=Mock(), _publish_zero_velocity=Mock(), get_logger=Mock())
    node._base_safety_loop()
    assert not node.driving and node._transit_pause == 'late map'
    goal.cancel_goal_async.assert_called_once()
    node._handle_emergency_stop.assert_not_called()


@pytest.mark.parametrize('second_status', [GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED])
def test_absolute_leg_replans_after_abort_but_never_after_external_cancel(second_status):
    node = object.__new__(PickupControl)
    parked = (1., 2., .1)
    node.__dict__.update(_lock=RLock(), _wait_transit_pose=Mock(return_value=parked),
                         _send_goal=Mock(), _ensure_active=Mock(), _lock_navigation=Mock(),
                         _check_drive=Mock(), _sleep_cancelable=Mock(), get_logger=Mock(),
                         get_clock=Mock(), navigator=object(), _wait_result=Mock(side_effect=[
                             SimpleNamespace(status=GoalStatus.STATUS_ABORTED), SimpleNamespace(status=second_status)]))
    if second_status == GoalStatus.STATUS_SUCCEEDED:
        assert node._navigate_roundtrip(1, Mock(), 'waiting', 180., parked, .18) == parked
    else:
        with pytest.raises(RuntimeError, match='Unexpected'):
            node._navigate_roundtrip(1, Mock(), 'waiting', 180., parked, .18)
    assert node._send_goal.call_count == 2
    assert node._transit_handle is None and not node._awaiting_transit


@pytest.mark.parametrize('target', [
    (.365076, .049966, -.004642), (.355420, .093931, .000361),
])
@pytest.mark.parametrize('interrupt_at', [None, .14])
def test_dec03_marker_approach_uses_one_straight_goal(monkeypatch, target, interrupt_at):
    import b_view_comparison as trial

    node = Mock(pickup=(0., 0., 0.), voice_roundtrip=True)
    pose = [0., 0., 0.]
    node._parking_odom.side_effect = lambda: tuple(pose)
    node._map_pose.side_effect = node._parking_odom.side_effect
    heading = math.atan2(target[1], target[0])
    monkeypatch.setattr(trial, 'staged_entry_target', lambda *args: (target, heading))
    travels = []

    def motion(op, kind, amount, *, continuous=False, reroute=False):
        if kind == 'spin':
            pose[2] += amount
            return
        assert kind == 'advance' and op == 7 and continuous
        travels.append(amount)
        pause = len(travels) == 1 and interrupt_at is not None
        distance = interrupt_at if pause else amount
        pose[0] += distance * math.cos(pose[2])
        pose[1] += distance * math.sin(pose[2])
        if pause:
            raise pickup_control.ParkingReplan()

    node._parking_motion.side_effect = motion
    trial.marker_approach(node, 7, pickup_control.ParkingReplan, 23, trial.A_MARKER_REFERENCE)
    full = math.hypot(*target[:2])
    assert travels == pytest.approx([full] if interrupt_at is None else [full, full-interrupt_at])
    assert pose[:2] == pytest.approx(target[:2])


@pytest.mark.parametrize('distance', [.369, -.12])
@pytest.mark.parametrize('blocked', [True, False])
def test_continuous_goal_checks_upcoming_corridor_before_sending(distance, blocked):
    node = Mock(marker_pick_site='a', _lock=RLock())
    origin = (2., 3., 1.)
    node._parking_odom.return_value = origin
    kind = 'back_up' if distance < 0. else 'advance'
    if blocked:
        node._wait_for_final_clearance.side_effect = RuntimeError('occupied')
        with pytest.raises(RuntimeError, match='occupied'):
            PickupControl._parking_motion(node, 4, kind, abs(distance), continuous=True)
        node._execute_base_action.assert_not_called()
    else:
        PickupControl._parking_motion(node, 4, kind, abs(distance), continuous=True)
        sent = node._execute_base_action.call_args
        assert sent.args[0] is (node.parking_backup if distance < 0. else node.advance)
        assert sent.args[1].target.x == distance
        corners = node._wait_for_final_clearance.return_value
        assert sent.kwargs['straight_leg'] == (origin, distance, corners)
    sweep = .10 if distance > 0. else abs(distance)
    node._wait_for_final_clearance.assert_called_once_with(4, sweep, reversing=distance < 0.,
                                                         reroute=False)


@pytest.mark.parametrize('sample', [None, (1, False, [])])
def test_lost_clearance_during_single_goal_locks_and_cancels(sample):
    node = object.__new__(PickupControl)
    start = (0., 0., 0.)
    corners = [(.11, .26), (-.27, .26), (-.27, -.26), (.11, -.26)]
    node.__dict__.update(_lock=RLock(), permission=Mock(), driving=True, _transit_handle=Mock(),
                         _manual_drive_enabled=False, _publish_zero_velocity=Mock(),
                         get_logger=Mock(), _parking_odom=lambda: (.27, 0., 0.),
                         _clearance_sample=Mock(return_value=sample))
    node._check_drive = lambda: node._check_straight_segment(start, .36, corners)
    node._base_safety_loop()
    assert not node.driving
    node._transit_handle.cancel_goal_async.assert_called_once()
    distance, reverse = node._clearance_sample.call_args.args
    assert distance == pytest.approx(.09) and not reverse
    points, yaw = node._clearance_sample.call_args.kwargs['moving']
    assert points[0] == pytest.approx((.38, .26)) and yaw == 0.


def test_a_backup_trial_holds_can_and_finishes_release_in_place():
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        _lock=RLock(), stop_after_backup=True, auto_delivery=True, b_marker_pick=True,
        auto_pickup_b=False, aligned_pickup=(1., 2., .3), _set_route_footprint=Mock(),
        _set_state=Mock(), _back_away_from_pickup=Mock(), _ensure_active=Mock(),
        _lock_navigation=Mock(), _set_manual_drive=Mock(), get_logger=Mock(),
        _drive_to_waypoint=Mock(), _finish_task=Mock(), _start_operation=Mock(),
        _publish_zero_velocity=Mock(), state=TaskState.DRIVE_TO_PLACE)
    robot._on_cargo_ready(7)
    robot._back_away_from_pickup.assert_called_once_with(7, robot.aligned_pickup)
    robot._lock_navigation.assert_called_once()
    robot._set_state.assert_called_with(TaskState.DRIVE_TO_PLACE, 7)
    robot.palm_callback(SimpleNamespace(data=True))
    robot._start_operation.assert_not_called()
    robot._handle_release_request()
    robot._start_operation.assert_called_once_with(robot._release_sequence)
    robot._after_release_home(8)
    robot._set_route_footprint.assert_called_with(8, carrying=False)
    robot._finish_task.assert_called_once_with(8)
    robot._drive_to_waypoint.assert_not_called()


def test_a_backup_trial_waits_at_observation_and_ignores_voice_fetch():
    robot = object.__new__(PickupControl)
    robot.__dict__.update(
        mapping_only=False, stop_after_backup=True, start_at_observation=True,
        observation=(1., 2., .3), waiting=(0., 0., 0.), _publish_command_status=Mock(),
        _check_route_b_sequence=Mock(), _wait_transit_pose=Mock(return_value=(1., 2., .3)))
    robot.command_callback(SimpleNamespace(action='fetch', target_class='coke'))
    assert robot._publish_command_status.call_args.args[0] is False
    robot._check_route_b_sequence.assert_not_called()
    robot._wait_for_route_start(7)
    robot._check_route_b_sequence.assert_called_once_with(7)


def test_marker_forward_sweep_moves_with_base_and_stops_for_persistent_cell():
    import numpy as np

    from pickup_localization import clear_forward_footprint

    node = Mock()
    grid = np.zeros((100, 100), dtype=np.uint8)
    grid[40, 60] = 254  # Cell starts 50 cm ahead of the initial axle.
    start = (0., 0., 0.)
    corners = [(.11, .26), (-.27, .26), (-.27, -.26), (.11, -.26)]

    def sample(distance, reverse, *, moving):
        assert not reverse and distance == pytest.approx(.10)
        polygon, yaw = moving
        return (1, clear_forward_footprint(grid, .025, (-1., -1.), polygon, yaw, distance), polygon)

    node._clearance_sample.side_effect = sample
    node._parking_odom.return_value = start
    assert PickupControl._check_straight_segment(node, start, .40, corners) == 0.
    node._parking_odom.return_value = (.30, 0., 0.)
    with pytest.raises(pickup_control.FeedbackPending, match='Obstacle'):
        PickupControl._check_straight_segment(node, start, .40, corners)
