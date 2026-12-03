"""Exercise bringup failure paths without starting any robot processes."""

import os
import json
import signal
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call

import pytest
import yaml

import eated_auto as auto


def test_stationary_pick_has_only_a_stop_velocity_input():
    commands = dict(auto.stages(stationary_pick=True))
    assert list(commands) == ['joy', 'hardware', 'moveit', 'camera', 'vision', 'mux', 'control']
    assert 'stationary_pick_only:=true' in commands['control']
    assert '/cmd_vel:=/navigation/pickup_stop' in commands['control']
    mux = commands['mux']
    config = yaml.safe_load(Path(mux[mux.index('--params-file') + 1]).read_text())
    inputs = config['twist_mux']['ros__parameters']['topics']
    assert [item['topic'] for item in inputs.values()] == ['/navigation/pickup_stop']
    assert '/cmd_vel_out:=/cmd_vel' in mux


def test_final_a_resume_requires_a_nearby_pose_and_keeps_obstacle_sensing(tmp_path):
    """Limit the local mask override to the short A approach."""

    options = dict(navigation_check_b=True, b_view_comparison=True,
                   navigation_map=auto.WORKSPACE / 'maps/lab_remap_01.yaml',
                   b_marker_pick=True, marker_pick_site='a')
    with pytest.raises(ValueError, match='immediately in front'):
        auto.prepare_pickup(tmp_path, resume_a_final=(0., 0., 0.), **options)
    seed = (3.03998, 2.64845, 1.82515)
    assert auto.prepare_pickup(tmp_path, resume_a_final=seed, **options) == seed
    nav = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())
    local = nav['local_costmap']['local_costmap']['ros__parameters']
    assert local['eated_local_keepout'] is False
    assert local['publish_frequency'] == 5. <= local['update_frequency']
    behaviors = nav['behavior_server']['ros__parameters']
    for name in ('drive_on_heading', 'backup'):
        assert behaviors[name]['acceleration_limit'] > 0.
        assert behaviors[name]['deceleration_limit'] < 0.
        assert 0. < behaviors[name]['minimum_speed'] < .025
    assert local['voxel_layer']['enabled'] and local['voxel_layer']['scan']['marking']
    assert 'eated_local_keepout' not in nav['global_costmap']['global_costmap']['ros__parameters']


def test_pose_estimator_pumps_ros_while_child_runs():
    """Feedback callbacks can run before the scan matcher exits."""
    callbacks = []

    def on_wait():
        callbacks.append('joy')
        time.sleep(.005)

    auto.run_pose_estimator([sys.executable, '-c', 'import time; time.sleep(.08)'], on_wait)
    assert len(callbacks) >= 2


def test_mapping_starts_only_manual_drive_after_new_map_and_home():
    commands = dict(auto.stages(mapping=True))
    assert list(commands) == ['joy', 'hardware', 'moveit', 'mux', 'mapping', 'control', 'joystick']
    assert 'mapping.launch.py' in commands['mapping']
    assert 'mapping_only:=true' in commands['control']
    assert '/cmd_vel:=/navigation/pickup_stop' in commands['control']
    assert '/cmd_vel:=/navigation/joystick' in commands['joystick']
    assert 'mapping_drive_profile:=true' in commands['joystick']
    assert 'mapping_drive_profile:=true' not in dict(auto.stages())['joystick']


def test_mapping_ready_requires_an_observed_grid():
    observer = auto.Readiness.__new__(auto.Readiness)
    observer.received = {}
    assert not observer.ready('mapping')
    grid = SimpleNamespace(header=SimpleNamespace(frame_id='map'),
                           info=SimpleNamespace(width=2, height=2), data=[-1]*4)
    observer.receive('mapping', grid)
    assert not observer.ready('mapping')
    grid.data[0] = 0
    assert observer.ready('mapping')


def test_navigation_check_b_uses_registered_route(tmp_path, monkeypatch):
    """Select the observation and B waypoints while retaining the waiting pose check."""
    import yaml

    navigation_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    route_file = navigation_map.with_name(f'{navigation_map.stem}_waypoints.yaml')
    route = yaml.safe_load(route_file.read_text())['waypoints']
    estimate = {'best': route['waiting']}
    (tmp_path / 'waiting_pose_estimate.json').write_text(json.dumps(estimate))
    monkeypatch.setattr(auto, 'run_pose_estimator', lambda *args: None)
    auto.prepare_pickup(tmp_path, navigation_map=navigation_map, navigation_check_b=True)
    config = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())
    params = config['control_node']['ros__parameters']
    assert params['pickup_localization_map'] == str(navigation_map)
    assert params['navigation_check_b'] is True
    for name, key in [('waiting', 'waiting'), ('observation', 'observation'),
                      ('pickup', 'pickup_b')]:
        assert params[f'{name}_xy_yaw'] == [route[key][axis] for axis in ('x', 'y', 'yaw')]
    nav = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())
    controller = nav['controller_server']['ros__parameters']
    assert controller['controller_plugins'] == ['FollowPath', 'PickupApproach']
    assert controller['PickupApproach']['use_collision_detection'] is True
    assert nav['velocity_smoother']['ros__parameters']['min_velocity'][0] == -.045
    assert controller['general_goal_checker']['xy_goal_tolerance'] == .065
    from math import hypot
    from xml.etree import ElementTree
    tree = ElementTree.parse(auto.WORKSPACE / 'src/eated_navigation/config/pickup_b_approach.xml')
    planner_id = tree.find('.//ComputePathToPose').attrib['planner_id']
    planner = nav['planner_server']['ros__parameters']
    assert planner_id in planner['planner_plugins'] and planner_id != 'GridBased'
    assert planner['GridBased']['tolerance'] == .5
    window = planner[planner_id]['tolerance']
    stop_radius = controller[tree.find('.//FollowPath').attrib['goal_checker_id']][
        'xy_goal_tolerance']
    # Replay the observed 5 cm substitute endpoint and budget for a diagonal cell too.
    assert window == .05 and stop_radius > 0
    assert hypot(window, window) + stop_radius < .10
    assert controller['progress_checker']['required_movement_radius'] == .05
    assert controller['progress_checker']['required_movement_angle'] == .20


def test_navigation_start_retries_partial_keepout_before_nav2_activation():
    """A partial lifecycle failure cannot fall through to wheel/arm control."""
    manager_calls = Mock()

    def manager(name, responses):
        def start(request):
            manager_calls(name, request.command)
            return SimpleNamespace(
                done=lambda: True, result=lambda: SimpleNamespace(success=next(responses)))

        return SimpleNamespace(service_is_ready=lambda: True, call_async=start)

    observer = SimpleNamespace(
        received={}, report=Mock(), spin=Mock(), fresh=Mock(return_value=True),
        keepout_ready=Mock(return_value=True), ready=Mock(return_value=True),
        keepout_services=[SimpleNamespace(service_is_ready=lambda: True)],
        navigation_startup_request=lambda: SimpleNamespace(STARTUP=0),
        navigation_managers={
            'keepout': manager('keepout', iter([False, True])),
            'localization': manager('localization', iter([True])),
            'navigation': manager('navigation', iter([True])),
        })
    processes = Mock()
    from builtin_interfaces.msg import Time
    observer.node = Mock()
    observer.node.get_clock().now().to_msg.return_value = Time()
    observer.set_amcl_pose = Mock()
    auto.start_navigation(observer, processes, ['nav2'], timeout=1, seed=(1., 2., .3))
    request, = observer.set_amcl_pose.call_async.call_args.args
    assert request.pose.pose.pose.position.x == 1.
    assert request.pose.pose.covariance[0] > 0 and request.pose.pose.covariance[35] > 0
    assert manager_calls.call_args_list == [
        call('keepout', 0), call('keepout', 0), call('localization', 0), call('navigation', 0),
    ]
    assert processes.start.call_count == 2
    processes.stop.assert_called_once_with('navigation')
    observer.ready.assert_called_once_with('navigation')


def test_keepout_ready_requires_the_occupancy_grid():
    info = SimpleNamespace(type=0, filter_mask_topic='/keepout_mask')
    received = {'keepout': (0, info)}
    observer = SimpleNamespace(received=received)
    assert not auto.Readiness.keepout_ready(observer)
    mask = SimpleNamespace(info=SimpleNamespace(width=2, height=1),
                           header=SimpleNamespace(frame_id='map'), data=[0, 100])
    received['keepout_mask'] = (0, mask)
    assert auto.Readiness.keepout_ready(observer)
    mask.data = []
    assert not auto.Readiness.keepout_ready(observer)


@pytest.mark.parametrize('map_name, pickup_key', [
    ('lab_20261118_145438', 'pickup'),
    ('lab_remap_01', 'pickup_a'),
])
def test_marker_profile_yaml_has_no_aliases(tmp_path, monkeypatch, map_name, pickup_key):
    """Use the default pickup for both maps without emitting ROS YAML aliases."""
    import yaml

    navigation_map = auto.WORKSPACE / 'maps' / f'{map_name}.yaml'
    waypoint_file = navigation_map.with_name(navigation_map.stem + '_waypoints.yaml')
    route = yaml.safe_load(waypoint_file.read_text())
    (tmp_path / 'waiting_pose_estimate.json').write_text(
        json.dumps({'best': route['waypoints']['waiting']}))
    monkeypatch.setattr(auto, 'run_pose_estimator', lambda *args: None)
    auto.prepare_pickup(tmp_path, auto_delivery=True, navigation_map=navigation_map,
                        align_marker=True)
    params = (tmp_path / 'pickup_nav2.yaml').read_text()
    assert not any(isinstance(event, yaml.AliasEvent) for event in yaml.parse(params))
    control = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())
    expected = [route['waypoints'][pickup_key][key] for key in ('x', 'y', 'yaw')]
    assert control['control_node']['ros__parameters']['pickup_xy_yaw'] == expected


def test_audit_is_opt_in_and_does_not_change_poses(tmp_path):
    """Audit mode records legacy inference and compares targets without Pick."""
    import yaml
    normal = dict(auto.stages())
    audit = dict(auto.stages(tmp_path))
    assert 'localization_mode:=legacy' in audit['vision']
    assert 'airpod_top_plane_audit:=true' in audit['vision']
    assert 'airpod_top_plane_audit:=true' not in normal['vision']
    assert not any('observation_output' in arg for arg in normal['vision'])
    assert audit['hardware'] == normal['hardware']
    auto.write_audit_config(tmp_path)
    expected = yaml.safe_load(
        (auto.WORKSPACE / 'src/control_pkg/config/control.yaml').read_text())
    actual = yaml.safe_load((tmp_path / 'control_audit.yaml').read_text())
    expected['control_node']['ros__parameters']['pick_enabled'] = False
    expected['control_node']['ros__parameters']['grasp_target_mode'] = 'profile'
    assert actual == expected


def test_normal_bringup_uses_profiles_and_airpod_top_surface():
    """The standard launch reads the same profile and AirPods settings as trials."""
    import yaml
    normal = dict(auto.stages())
    assert not any('control_profile_trial' in arg for arg in normal['control'])
    assert 'airpod_top_plane_audit:=true' not in normal['vision']
    control = yaml.safe_load(
        (auto.WORKSPACE / 'src/control_pkg/config/control.yaml').read_text()
    )['control_node']['ros__parameters']
    vision = yaml.safe_load(
        (auto.WORKSPACE / 'src/vision_pkg/config/vision2.yaml').read_text()
    )['vision_node2']['ros__parameters']
    assert control['pick_enabled'] is True
    assert control['grasp_target_mode'] == 'profile'
    assert set(control['grasp_profiles']) == set(control['supported_targets'])
    assert control['grasp_profiles']['tissue']['tool_target_z_offset_m'] == 0.03
    assert vision['airpod_top_plane_audit'] is True


def test_profile_trial_records_same_targets_as_normal_config(tmp_path):
    """A supervised trial adds observations without changing grasp targets."""
    import yaml
    normal = dict(auto.stages())
    trial = dict(auto.stages(profile_trial_directory=tmp_path))
    assert normal['hardware'] == trial['hardware']
    assert not any('control_profile_trial' in arg for arg in normal['control'])
    assert f'config_file:={tmp_path / "control_profile_trial.yaml"}' in trial['control']
    assert any('observation_output_directory' in arg for arg in trial['vision'])
    assert 'airpod_top_plane_audit:=true' in trial['vision']
    auto.write_profile_trial_config(tmp_path)
    source = yaml.safe_load(
        (auto.WORKSPACE / 'src/control_pkg/config/control.yaml').read_text())
    result = yaml.safe_load((tmp_path / 'control_profile_trial.yaml').read_text())
    source['control_node']['ros__parameters']['grasp_target_mode'] = 'profile'
    source['control_node']['ros__parameters']['pick_enabled'] = True
    assert result == source


def test_shutdown_publishes_one_stop_even_with_busy_callbacks(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(auto.time, 'monotonic', lambda: clock[0])
    messages = []

    def spin():
        clock[0] += 0.001

    observer = SimpleNamespace(
        command_type=lambda: SimpleNamespace(header=SimpleNamespace()),
        node=SimpleNamespace(get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(to_msg=lambda: 'stamp'))),
        stop_publisher=SimpleNamespace(publish=messages.append), spin=spin)
    auto.Readiness.stop_control(observer)
    assert len(messages) == 1
    assert messages[0].action == 'stop'
    assert clock[0] >= 2.0


def test_neutral_joy_requires_live_buttons_and_axes():
    observer = auto.Readiness.__new__(auto.Readiness)
    observer.received = {}
    assert not observer.ready('joy')
    message = SimpleNamespace(buttons=[0, 0, 0, 0], axes=[0.0, 0.0])
    observer.receive('joy', message)
    assert observer.ready('joy')
    message.buttons[3] = 1
    assert not observer.ready('joy')
    message.buttons[3] = 0
    message.axes[0] = 0.5
    assert not observer.ready('joy')
    message.axes[0] = 0.0
    observer.received['joy'] = (time.monotonic() - 2, message)
    assert not observer.ready('joy')


def test_error_does_not_count_as_control_ready():
    observer = auto.Readiness.__new__(auto.Readiness)
    observer.state = 'RETURN_HOME'
    assert not observer.ready('control')
    observer.state = 'ERROR'
    with pytest.raises(RuntimeError, match='ERROR'):
        observer.ready('control')
    observer.state = 'IDLE'
    assert observer.ready('control')


def test_wait_times_out_and_stops_on_dead_process():
    observer = SimpleNamespace(
        spin=lambda: None, fresh=lambda key: True, ready=lambda name: False)
    processes = SimpleNamespace(check=lambda: None)
    with pytest.raises(RuntimeError, match='준비되지'):
        auto.wait_ready('hardware', observer, processes, 0.01)

    def failed():
        raise RuntimeError('child failed')

    processes.check = failed
    with pytest.raises(RuntimeError, match='child failed'):
        auto.wait_ready('hardware', observer, processes, 1)


def test_joy_disconnect_prevents_next_startup_stage():
    observer = SimpleNamespace(
        spin=lambda: None, fresh=lambda key: False, ready=lambda name: True)
    with pytest.raises(RuntimeError, match='조이스틱'):
        auto.wait_ready('control', observer,
                        SimpleNamespace(check=lambda: None), 1)


def test_cleanup_continues_after_one_failure(tmp_path):
    processes = auto.Processes(tmp_path)
    order = []

    def stop(name):
        order.append(name)
        if name == 'vision':
            raise RuntimeError('example failure')

    processes.stop = stop
    errors = processes.close()
    assert order == ['joystick', 'control', 'navigation', 'mapping', 'mux', 'vision', 'camera',
                     'moveit', 'hardware', 'joy']
    assert len(errors) == 1


def test_headless_environment_and_manual_drive_order(monkeypatch):
    monkeypatch.setenv('DISPLAY', ':0')
    monkeypatch.setenv('WAYLAND_DISPLAY', 'wayland-0')
    monkeypatch.setenv('PYTHONPATH', '/existing')
    env = auto.child_environment('vision')
    assert 'DISPLAY' not in env and 'WAYLAND_DISPLAY' not in env
    assert env['PYTHONPATH'].endswith(':/existing')
    names = [name for name, _ in auto.stages()]
    assert names.index('joy') < names.index('hardware')
    assert names.index('control') < names.index('joystick')


def test_a_marker_trial_can_start_at_waiting(monkeypatch):
    """The normal waiting start must also be available to the A pickup trial."""
    monkeypatch.setattr(sys, 'argv', ['eateded', '--dry-run', '--navigation-check-b',
                                     '--a-marker-pick', '--scan-guarded-turn'])
    assert auto.main() == 0


def test_a_delivery_roundtrip_includes_delivery_and_regular_recognition(tmp_path, monkeypatch):
    import xml.etree.ElementTree as ET

    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    sites = yaml.safe_load(nav_map.with_name('lab_remap_01_waypoints.yaml').read_text())['waypoints']
    estimator = Mock(side_effect=AssertionError('unexpected startup lidar fit'))
    monkeypatch.setattr(auto, 'run_pose_estimator', estimator)
    seed = auto.prepare_pickup(tmp_path, navigation_map=nav_map, auto_delivery=True,
                               navigation_check_b=True, marker_pick_site='a', b_marker_pick=True,
                               b_view_comparison=True, voice_roundtrip=True)
    assert seed == tuple(sites['waiting'][k] for k in ('x', 'y', 'yaw'))
    estimator.assert_not_called()
    cfg = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())['control_node']['ros__parameters']
    assert cfg['supervised_a_roundtrip'] and cfg['voice_roundtrip'] and cfg['auto_delivery']
    assert not cfg['start_at_observation']
    assert cfg['pickup_xy_yaw'] == [sites['pickup_a'][k] for k in ('x', 'y', 'yaw')]
    assert cfg['pickup_b_xy_yaw'] == [sites['pickup_b'][k] for k in ('x', 'y', 'yaw')]
    assert cfg['delivery_xy_yaw'] == [sites['delivery'][k] for k in ('x', 'y', 'yaw')]
    assert cfg['home_nav_footprint'] and 'recognition_pose_deg' not in cfg
    nav = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())
    local = nav['local_costmap']['local_costmap']['ros__parameters']
    assert local['eated_local_keepout'] is False and local['voxel_layer']['observation_sources'] == 'scan'
    for name in ('ObservationTransit', 'PickupApproach'):
        rpp = nav['controller_server']['ros__parameters'][name]
        assert rpp['use_collision_detection'] and rpp['max_allowed_time_to_collision_up_to_carrot'] == 0.
    assert 'eated_local_keepout' not in nav['global_costmap']['global_costmap']['ros__parameters']
    controller = nav['controller_server']['ros__parameters']
    approach = controller['PickupApproach']
    assert .06 < approach['desired_linear_vel'] <= auto.AUTO_LINEAR_LIMIT_M_S
    assert approach['min_approach_linear_velocity'] < approach['desired_linear_vel']
    assert controller['pickup_position']['yaw_goal_tolerance'] == .08
    tree = ET.parse(auto.WORKSPACE / 'src/eated_navigation/config/waiting_return.xml')
    follow = tree.find('.//FollowPath')
    checker = follow.attrib['goal_checker_id']
    assert follow.attrib['controller_id'] == 'ObservationTransit' and checker in controller['goal_checker_plugins']
    assert controller[checker] == {'plugin': 'nav2_controller::PositionGoalChecker', 'xy_goal_tolerance': .10}
    planner = nav['planner_server']['ros__parameters']
    waiting_planner = tree.find('.//ComputePathToPose').attrib['planner_id']
    assert waiting_planner in planner['planner_plugins']
    assert planner[waiting_planner]['use_final_approach_orientation'] and planner[waiting_planner]['tolerance'] == 0.


def test_a_waiting_transit_uses_turn_then_follow_and_checks_goal_yaw(tmp_path, monkeypatch):
    import xml.etree.ElementTree as ET

    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    waypoints = yaml.safe_load(nav_map.with_name('lab_remap_01_waypoints.yaml').read_text())['waypoints']
    (tmp_path / 'waiting_pose_estimate.json').write_text(json.dumps({'best': waypoints['waiting']}))
    monkeypatch.setattr(auto, 'run_pose_estimator', lambda *args: None)
    auto.prepare_pickup(tmp_path, navigation_map=nav_map, navigation_check_b=True,
                        b_view_comparison=True, b_marker_pick=True, marker_pick_site='a')
    params = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())['controller_server']['ros__parameters']
    tree = ET.parse(auto.WORKSPACE / 'src/eated_navigation/config/observation_transit.xml')
    follow = tree.find('.//FollowPath')
    transit = params[follow.attrib['controller_id']]
    assert follow.attrib['controller_id'] in params['controller_plugins']
    assert follow.attrib['goal_checker_id'] == 'general_goal_checker'
    assert transit['use_rotate_to_heading'] and transit['use_collision_detection']
    assert 'max_allowed_time_to_collision_up_to_carrot' not in transit
    assert transit['desired_linear_vel'] == auto.AUTO_LINEAR_LIMIT_M_S


@pytest.mark.parametrize('common', [[], ['--timeout', '120'], ['--dry-run'],
                                    ['--dry-run', '--navigation-map', 'custom.yaml']])
def test_default_is_the_complete_voice_roundtrip(common):
    args = auto.parse_args(common)
    assert args == auto.parse_args(['--a-delivery-roundtrip', *common])
    assert args.navigation_enabled and args.auto_delivery and args.a_delivery_roundtrip
    assert args.b_marker_pick and args.b_view_comparison and not args.start_at_observation
    assert not args.a_backup_trial


@pytest.mark.parametrize('options', [
    ['--local-pick'], ['--stationary-pick'], ['--manual-demo'], ['--mapping'],
    ['--navigation-check-b'], ['--a-backup-trial', '--assume-observation'],
])
def test_explicit_modes_do_not_inherit_default_roundtrip(options):
    args = auto.parse_args(['--dry-run', *options])
    assert not args.a_delivery_roundtrip
    assert args.navigation_enabled == (options[0] in ('--navigation-check-b', '--a-backup-trial'))


def test_orphan_parking_modifier_cannot_start_the_default_route():
    with pytest.raises(SystemExit) as error:
        auto.parse_args(['--resume-a-final', '3', '2', '1'])
    assert error.value.code == 2


def test_dry_run_does_not_need_ros_or_create_logs(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(auto, 'WORKSPACE', tmp_path)
    monkeypatch.setattr(sys, 'argv', ['eateded', '--dry-run'])
    assert auto.main() == 0
    preview = capsys.readouterr().out
    assert 'nav2_standby.launch.py' in preview and 'pickup_control.py' in preview
    assert 'lab_remap_01.yaml' in preview
    assert not (tmp_path / 'log').exists()


def test_child_exit_is_failure_even_when_exit_code_is_zero(tmp_path):
    processes = auto.Processes(tmp_path)
    processes.start('vision', [sys.executable, '-c', 'pass'])
    processes.children['vision'].wait(timeout=3)
    with pytest.raises(RuntimeError, match='code=0'):
        processes.check()
    assert processes.close() == []


def test_shutdown_signals_descendants_and_keeps_other_groups(tmp_path):
    child_marker = tmp_path / 'child_stopped'
    child_ready = tmp_path / 'child_ready'
    child_code = (
        'import signal, time\nfrom pathlib import Path\n'
        'def stop(*args):\n'
        f'    Path({str(child_marker)!r}).touch()\n'
        '    raise SystemExit(0)\n'
        'signal.signal(signal.SIGINT, stop)\n'
        f'Path({str(child_ready)!r}).touch()\n'
        'while True: time.sleep(0.05)\n'
    )
    parent_code = (
        'import signal, subprocess, sys\n'
        'signal.signal(signal.SIGINT, lambda *args: None)\n'
        f'child = subprocess.Popen([sys.executable, "-c", {child_code!r}])\n'
        'child.wait()\n'
    )
    unrelated = subprocess.Popen(
        [sys.executable, '-c', 'import time; time.sleep(30)'],
        start_new_session=True,
    )
    processes = auto.Processes(tmp_path)
    try:
        processes.start('hardware', [sys.executable, '-c', parent_code])
        deadline = time.monotonic() + 3
        while not child_ready.exists() and time.monotonic() < deadline:
            time.sleep(0.02)
        assert child_ready.exists()
        assert processes.close() == []
        assert child_marker.exists()
        assert unrelated.poll() is None
    finally:
        processes.close()
        os.killpg(unrelated.pid, signal.SIGTERM)
        unrelated.wait(timeout=3)


def test_reviewed_approach_uses_one_guarded_controller_and_no_start_trigger(tmp_path):
    import hashlib
    plan = tmp_path / 'plan.json'
    plan.write_text('{}')
    commands = dict(auto.stages(reviewed_approach_plan=plan))
    control = commands['control']
    assert any(x.endswith('high_approach_control.py') for x in control)
    assert f'reviewed_plan_path:={plan}' in control
    assert f'reviewed_plan_sha256:={hashlib.sha256(b"{}").hexdigest()}' in control
    assert not any('Trigger' in ' '.join(command) or 'service call' in ' '.join(command)
                   for command in commands.values())
    assert list(commands).count('control') == 1


@pytest.mark.parametrize('use_b', [False, True])
def test_roundtrip_uses_matching_pickup_and_spin_limits(tmp_path, monkeypatch, use_b):
    import yaml

    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    route = yaml.safe_load(nav_map.with_name('lab_remap_01_waypoints.yaml').read_text())
    points = route['waypoints']
    (tmp_path / 'waiting_pose_estimate.json').write_text(json.dumps({'best': points['waiting']}))
    monkeypatch.setattr(auto, 'run_pose_estimator', lambda *args: None)
    auto.prepare_pickup(tmp_path, navigation_map=nav_map, empty_roundtrip=True,
                        roundtrip_pickup_b=use_b)
    values = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())
    control = values['control_node']['ros__parameters']
    assert control['roundtrip_pickup_b'] is use_b
    target = points['pickup_b' if use_b else 'pickup_a']
    assert control['pickup_xy_yaw'] == [target[key] for key in ('x', 'y', 'yaw')]
    nav = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())
    assert ('PickupApproach' in nav['controller_server']['ros__parameters']) == use_b
    assert ('PickupBPlanner' in nav['planner_server']['ros__parameters']['planner_plugins']) == use_b
    spin = nav['behavior_server']['ros__parameters']
    assert 0 < spin['min_rotational_vel'] <= spin['max_rotational_vel'] <= auto.AUTO_ANGULAR_LIMIT_RAD_S


def test_observation_mission_loads_both_pickups_and_alignment(tmp_path, monkeypatch):
    import yaml
    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    waypoints = yaml.safe_load(nav_map.with_name('lab_remap_01_waypoints.yaml').read_text())
    (tmp_path / 'waiting_pose_estimate.json').write_text(
        json.dumps({'best': waypoints['waypoints']['waiting']}))
    monkeypatch.setattr(auto, 'run_pose_estimator', lambda *args: None)
    auto.prepare_pickup(tmp_path, navigation_map=nav_map, auto_delivery=True,
                        align_marker=True, observe_boxes=True)
    values = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())
    control = values['control_node']['ros__parameters']
    assert control['observe_boxes'] and control['auto_delivery']
    assert control['pickup_marker_reference'] != control['pickup_b_marker_reference']
    assert control['observation_xy_yaw'] != control['pickup_b_xy_yaw']
    nav = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())
    assert 'PickupApproach' in nav['controller_server']['ros__parameters']['controller_plugins']
    behaviors = nav['behavior_server']['ros__parameters']['behavior_plugins']
    assert {'spin', 'drive_on_heading'} <= set(behaviors)


def test_joy_outage_stops_once_without_restarting_task():
    observer = Mock(state='ERROR', state_at=float('inf'))
    observer.fresh.side_effect = [False, False, True]
    lost = auto.monitor_joystick(observer, False)
    assert lost and auto.monitor_joystick(observer, lost)
    assert not auto.monitor_joystick(observer, lost)
    observer.stop_control.assert_called_once_with('F710 disconnected')


def test_joy_outage_with_unconfirmed_stop_falls_back_to_shutdown():
    observer = Mock(state='PICKING')
    observer.fresh.return_value = False
    with pytest.raises(RuntimeError, match='정지 확인 실패'):
        auto.monitor_joystick(observer, False)


def test_observation_start_uses_stationary_scans_and_original_waypoints(tmp_path, monkeypatch):
    import yaml

    registry = yaml.safe_load((auto.WORKSPACE / 'maps/lab_remap_01_waypoints.yaml').read_text())
    obs = registry['waypoints']['observation']
    pose = [obs[key] for key in ('x', 'y', 'yaw')]
    reports = [{'best': dict(obs, score_m=.019), 'scan_stamp_ns': i,
                'independent_search_agreement': 3} for i in range(3)]
    scan = Mock()
    monkeypatch.setattr(auto, 'run_pose_estimator', scan)
    (tmp_path / 'observation_pose_estimate.json').write_text(json.dumps(reports))
    result = auto.prepare_pickup(tmp_path, navigation_map=auto.WORKSPACE / 'maps/lab_remap_01.yaml',
                                 navigation_check_b=True, start_at_observation=True)
    args = scan.call_args.args[0]
    assert args[args.index('--scans')+1] == '3'
    assert list(result) == pose
    cfg = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())
    params = cfg['control_node']['ros__parameters']
    assert params['start_at_observation'] and params['observation_xy_yaw'] == pose
    assert params['waiting_xy_yaw'] != pose


@pytest.mark.parametrize('second_consistent', [True, False])
def test_observation_start_reacquires_a_disagreeing_batch_once(tmp_path, monkeypatch,
                                                             second_consistent):
    import yaml

    path = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    obs = yaml.safe_load(path.with_name('lab_remap_01_waypoints.yaml').read_text())[
        'waypoints']['observation']
    batch = []

    def capture(command, on_wait):
        reports = [{'scan_stamp_ns': i + 3*len(batch), 'independent_search_agreement': 3,
                    'best': dict(obs, score_m=.02)} for i in range(3)]
        if not batch or not second_consistent:
            reports[-1]['best']['y'] += .09
        batch.append(reports)
        (tmp_path / 'observation_pose_estimate.json').write_text(json.dumps(reports))

    monkeypatch.setattr(auto, 'run_pose_estimator', capture)
    kwargs = dict(navigation_map=path, navigation_check_b=True, start_at_observation=True)
    if second_consistent:
        assert auto.prepare_pickup(tmp_path, **kwargs) == tuple(obs[k] for k in ('x', 'y', 'yaw'))
    else:
        with pytest.raises(ValueError, match='matches disagree'):
            auto.prepare_pickup(tmp_path, **kwargs)
        assert not (tmp_path / 'pickup_control.yaml').exists()
    assert len(batch) == 2
    assert json.loads((tmp_path / 'observation_inconsistent.json').read_text()) == batch[0]


def test_release_camera_probes_keeps_joystick_and_motion_feedback():
    observer = SimpleNamespace(node=Mock(), camera_probes={'rgb': 1, 'depth': 2, 'info': 3},
                               received={k: object() for k in ('rgb', 'depth', 'info', 'joy', 'joints')})
    auto.Readiness.release_camera_probes(observer)
    auto.Readiness.release_camera_probes(observer)
    assert observer.node.destroy_subscription.call_args_list == [call(1), call(2), call(3)]
    assert set(observer.received) == {'joy', 'joints'}


@pytest.mark.parametrize('site', ['a', 'b'])
def test_assumed_observation_seeds_only_explicit_pick_trial(tmp_path, monkeypatch, site):
    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    estimator = Mock(side_effect=AssertionError('Unexpected initial lidar match'))
    monkeypatch.setattr(auto, 'run_pose_estimator', estimator)
    args = dict(navigation_map=nav_map, navigation_check_b=True, start_at_observation=True,
                b_view_comparison=True, b_marker_pick=True, assume_observation=True, marker_pick_site=site)
    seed = auto.prepare_pickup(tmp_path, **args)
    config = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())
    params = config['control_node']['ros__parameters']
    saved = yaml.safe_load(nav_map.with_name(nav_map.stem + '_waypoints.yaml').read_text())
    pickup = saved['waypoints']['pickup_' + site]
    assert params['marker_pick_site'] == site
    assert params['pickup_xy_yaw'] == [pickup[k] for k in ('x', 'y', 'yaw')]
    assert params['assume_observation'] and tuple(params['observation_xy_yaw']) == seed
    args['b_marker_pick'] = False
    with pytest.raises(ValueError, match='requires a marker pick trial at observation|A requires a fresh marker pickup trial'):
        auto.prepare_pickup(tmp_path, **args)
    estimator.assert_not_called()


def test_same_pose_resume_at_a_stage(tmp_path, monkeypatch):
    """Resume only from a nearby, box-facing pose and keep marker A selected."""
    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    opts = dict(navigation_map=nav_map, navigation_check_b=True, b_view_comparison=True,
                b_marker_pick=True, marker_pick_site='a')
    monkeypatch.setattr(auto, 'run_pose_estimator', Mock(side_effect=AssertionError))
    pose = (3.08, 2.43, 1.638)
    assert auto.prepare_pickup(tmp_path, resume_view_stage=pose, **opts) == pose
    params = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())['control_node']['ros__parameters']
    assert params['view_stage_start'] == list(pose) and params['marker_pick_site'] == 'a'
    with pytest.raises(ValueError):
        auto.prepare_pickup(tmp_path, resume_view_stage=(*pose[:2], 0.), **opts)


def test_a_backup_trial_config_starts_at_observation(tmp_path, monkeypatch):
    nav_map = auto.WORKSPACE / 'maps/lab_remap_01.yaml'
    sites = yaml.safe_load(nav_map.with_name('lab_remap_01_waypoints.yaml').read_text())['waypoints']
    best = dict(sites['observation'], score_m=.02)
    reports = [dict(best=best, scan_stamp_ns=i, independent_search_agreement=3) for i in range(3)]
    (tmp_path / 'observation_pose_estimate.json').write_text(json.dumps(reports))
    monkeypatch.setattr(auto, 'run_pose_estimator', lambda *args: None)
    seed = auto.prepare_pickup(
        tmp_path, navigation_map=nav_map, auto_delivery=True, navigation_check_b=True,
        marker_pick_site='a', b_marker_pick=True, b_view_comparison=True, scan_guarded_turn=True,
        start_at_observation=True, voice_roundtrip=True, stop_after_backup=True)
    cfg = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())['control_node']['ros__parameters']
    assert tuple(seed) == tuple(cfg['observation_xy_yaw'])
    assert cfg['start_at_observation'] and cfg['stop_after_backup'] and cfg['marker_pick_site'] == 'a'
    assert cfg['auto_delivery'] and cfg['b_marker_pick'] and cfg['scan_guarded_turn']
    nav = yaml.safe_load((tmp_path / 'pickup_nav2.yaml').read_text())
    checker = nav['controller_server']['ros__parameters']['pickup_position']
    assert checker['plugin'] == 'nav2_controller::SimpleGoalChecker'
    assert checker['yaw_goal_tolerance'] == .08
    assert not nav['planner_server']['ros__parameters']['PickupBPlanner']['use_final_approach_orientation']


def test_monitor_conversion_error_keeps_checking_joy_and_children(monkeypatch):
    observer, processes = Mock(), Mock()
    conversion = RuntimeError('Unable to convert call argument to Python object (details)')
    observer.spin.side_effect = [conversion, conversion, None, conversion, KeyboardInterrupt()]
    watch = Mock(return_value=False)
    monkeypatch.setattr(auto, 'monitor_joystick', watch)
    with pytest.raises(KeyboardInterrupt):
        auto.monitor_running(observer, processes)
    assert watch.call_count == 4 and processes.check.call_count == 5
    assert 'Traceback' in observer.report.call_args.args[0]


@pytest.mark.parametrize('error,attempts', [('other error', 1),
    ('Unable to convert call argument to Python object', 3)])
def test_monitor_persistent_or_unrelated_error_surfaces(error, attempts):
    observer = Mock()
    observer.spin.side_effect = RuntimeError(error)
    with pytest.raises(RuntimeError, match=error):
        auto.monitor_running(observer, Mock())
    assert observer.spin.call_count == attempts


def test_backup_trial_can_skip_only_startup_scan(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['eateded', '--a-backup-trial', '--assume-observation', '--dry-run'])
    assert auto.main() == 0
    monkeypatch.setattr(auto, 'run_pose_estimator', Mock(side_effect=AssertionError))
    seed = auto.prepare_pickup(
        tmp_path, navigation_map=auto.WORKSPACE / 'maps/lab_remap_01.yaml',
        navigation_check_b=True, start_at_observation=True, assume_observation=True,
        b_view_comparison=True, b_marker_pick=True, marker_pick_site='a',
        scan_guarded_turn=True, auto_delivery=True, voice_roundtrip=True, stop_after_backup=True)
    params = yaml.safe_load((tmp_path / 'pickup_control.yaml').read_text())['control_node']['ros__parameters']
    assert seed == tuple(params['observation_xy_yaw'])
    assert params['stop_after_backup'] and params['scan_guarded_turn']
    assert not params.get('assume_observation')
