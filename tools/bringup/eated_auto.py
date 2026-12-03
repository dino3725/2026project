"""Supervise sequential Jetson bringup in one foreground SSH terminal."""

import argparse
from datetime import datetime
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback


WORKSPACE = Path(__file__).resolve().parents[2]
MANAGED_NODES = {
    'controller_manager', 'robot_state_publisher', 'move_group',
    'd435i', 'vision_node2', 'vision_node', 'hand_gesture_node',
    'joy_node', 'total_control_node', 'control_node',
    'measurement_control', 'calibration_control',
    'd435i_mount_tf_publisher', 'eated_auto_monitor',
    'twist_mux', 'amcl', 'map_server', 'bt_navigator',
    'cartographer_node', 'cartographer_occupancy_grid_node',
}
PICKUP_MAP = WORKSPACE / 'maps/lab_20261118_145438.yaml'
PICKUP_WAYPOINTS = PICKUP_MAP.with_name(PICKUP_MAP.stem + '_waypoints.yaml')
AUTO_LINEAR_LIMIT_M_S = 0.18
AUTO_ANGULAR_LIMIT_RAD_S = 0.32
NAVIGATION_MANAGERS = ('keepout', 'localization', 'navigation')


class NavigationStartupError(RuntimeError):
    """Report a Nav2 bringup fault that can be retried while wheels are locked."""


def stages(audit_directory=None, reviewed_approach_plan=None,
           profile_trial_directory=None, pickup_directory=None, navigation_map=PICKUP_MAP,
           marker_view_audit=False, mapping=False, manual_demo=False, stationary_pick=False, coke_reach_trial=False, scan_guarded_turn=False):
    """Keep manual-drive startup after control has finished HOME."""
    commands = [
        ('joy', ['ros2', 'run', 'joy', 'joy_node', '--ros-args',
                 '-p', 'device_id:=0', '-p', 'deadzone:=0.05',
                 '-p', 'autorepeat_rate:=20.0']),
        ('hardware', ['sg', 'dialout', '-c',
                      str(WORKSPACE / 'eated_hardware.sh')]),
        ('moveit', [str(WORKSPACE / 'eated_moveit.sh')]),
        ('camera', ['ros2', 'launch', 'realsense2_camera', 'rs_launch.py',
                    'camera_namespace:=realsense', 'camera_name:=d435i',
                    'enable_color:=true', 'enable_depth:=true',
                    'align_depth.enable:=true', 'pointcloud.enable:=false']),
        ('vision', ['ros2', 'launch', 'vision_pkg', 'vision2.launch.py',
                    f'model_path:={WORKSPACE / "best.pt"}']),
        ('control', ['ros2', 'launch', 'control_pkg', 'control.launch.py']),
        ('joystick', ['ros2', 'run', 'joystick_pkg', 'total_control']),
    ]

    if audit_directory is not None:
        for name, command in commands:
            if name == 'vision':
                command.extend([
                    f'observation_output_directory:={audit_directory / "observations"}',
                    'airpod_top_plane_audit:=true',
                    'localization_mode:=legacy'])
            if name == 'control':
                command.append(f'config_file:={audit_directory / "control_audit.yaml"}')
    if profile_trial_directory is not None:
        for name, command in commands:
            if name == 'vision':
                command.extend([
                    f'observation_output_directory:={profile_trial_directory / "observations"}',
                    'airpod_top_plane_audit:=true'])
            if name == 'control':
                command.append(
                    f'config_file:={profile_trial_directory / "control_profile_trial.yaml"}')
    if reviewed_approach_plan is not None:
        import hashlib
        path = Path(reviewed_approach_plan).resolve()
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        commands = [(name, [sys.executable,
                     str(WORKSPACE / 'tools/vision_eval/high_approach_control.py'),
                     '--ros-args', '--params-file',
                     str(WORKSPACE / 'src/control_pkg/config/control.yaml'),
                     '-p', f'reviewed_plan_path:={path}',
                     '-p', f'reviewed_plan_sha256:={digest}'] if name == 'control' else command)
                    for name, command in commands]
    if pickup_directory is not None or mapping:
        navigation = WORKSPACE / 'src/eated_navigation/config'
        control = WORKSPACE / 'src/control_pkg/config/control.yaml'
        if mapping:
            map_stage = ('mapping', ['ros2', 'launch', 'eated_navigation',
                                     'mapping.launch.py', 'start_rviz:=false'])
            control_args = ['-p', 'mapping_only:=true']
        else:
            map_stage = ('navigation', [
                'ros2', 'launch', 'eated_navigation', 'nav2_standby.launch.py',
                f'map:={navigation_map}', 'autostart:=false', 'keepout_autostart:=false',
                f'params_file:={pickup_directory / "pickup_nav2.yaml"}'])
            control_args = ['--params-file', str(pickup_directory / 'pickup_control.yaml')]
        commands[5:7] = [
            ('mux', ['ros2', 'run', 'twist_mux', 'twist_mux', '--ros-args',
                     '--params-file', str(navigation / 'pickup_mux.yaml'),
                     '-r', '/cmd_vel_out:=/cmd_vel']),
            map_stage,
            ('control', [sys.executable, str(WORKSPACE / 'tools/bringup/pickup_control.py'),
                         '--ros-args', '--params-file', str(control), *control_args,
                         '-r', '/cmd_vel:=/navigation/pickup_stop']),
            ('joystick', commands[6][1] + [
                '--ros-args', '-p', 'silent_when_disabled:=true',
                '-r', '/cmd_vel:=/navigation/joystick']),
        ]
        if mapping:
            commands = [(name, cmd) for name, cmd in commands if name not in ('camera', 'vision')]
            commands[-1][1].extend(['-p', 'mapping_drive_profile:=true'])
    if manual_demo:
        config = WORKSPACE / 'src'
        commands[5:7] = [
            ('mux', ['ros2', 'run', 'twist_mux', 'twist_mux', '--ros-args',
                     '--params-file', str(config / 'eated_navigation/config/manual_demo_mux.yaml'),
                     '-r', '/cmd_vel_out:=/cmd_vel']),
            ('control', [sys.executable, str(WORKSPACE / 'tools/bringup/manual_demo.py'),
                         '--ros-args', '--params-file', str(config / 'control_pkg/config/control.yaml'),
                         '-r', '/cmd_vel:=/navigation/pickup_stop']),
            ('joystick', commands[6][1] + ['--ros-args', '-p', 'silent_when_disabled:=true',
                                           '-r', '/cmd_vel:=/navigation/joystick']),
        ]
    if stationary_pick:
        config = WORKSPACE / 'src'
        commands[5:] = [
            ('mux', ['ros2', 'run', 'twist_mux', 'twist_mux', '--ros-args',
                     '--params-file', str(config / 'eated_navigation/config/stationary_mux.yaml'),
                     '-r', '/cmd_vel_out:=/cmd_vel']),
            ('control', ['ros2', 'run', 'control_pkg', 'control_node', '--ros-args',
                         '--params-file', str(config / 'control_pkg/config/control.yaml'),
                         '-p', 'stationary_pick_only:=true',
                         '-r', '/cmd_vel:=/navigation/pickup_stop']),
        ]
    if scan_guarded_turn:
        dict(commands)['mux'].extend(['-p', 'topics.marker_turn.topic:=/navigation/marker_turn',
                                      '-p', 'topics.marker_turn.timeout:=0.15',
                                      '-p', 'topics.marker_turn.priority:=15'])
    if coke_reach_trial:
        if not stationary_pick:
            raise ValueError('Coke reach trial requires the stationary wheel lock')
        dict(commands)['control'].extend(['-p', 'coke_reach_trial:=true'])
    if marker_view_audit:
        import yaml
        config = WORKSPACE / 'src/control_pkg/config'
        pose = yaml.safe_load((config / 'pickup_marker.yaml').read_text())
        view_pose = pose['pickup_marker_view_pose_deg']
        commands[5:7] = [
            ('control', [sys.executable, str(WORKSPACE / 'tools/bringup/pickup_control.py'),
                         '--ros-args', '--params-file', str(config / 'control.yaml'),
                         '-p', 'marker_view_audit:=true',
                         '-p', f'pickup_marker_view_pose_deg:={view_pose}']),
        ]
    return commands


def run_pose_estimator(command, on_wait=None):
    """Keep consuming ROS feedback during the lidar scan match."""
    if on_wait is None:
        subprocess.run(command, check=True, timeout=30, stdout=subprocess.DEVNULL)
        return
    process = subprocess.Popen(command, stdout=subprocess.DEVNULL)
    deadline = time.monotonic() + 30
    try:
        while process.poll() is None:
            if time.monotonic() >= deadline:
                raise subprocess.TimeoutExpired(command, 30)
            on_wait()
        if process.returncode:
            raise subprocess.CalledProcessError(process.returncode, command)
    finally:
        if process.poll() is None:
            process.kill()
            process.wait(timeout=3)


def prepare_pickup(directory, auto_delivery=False, navigation_map=PICKUP_MAP,
                   align_marker=False, on_wait=None, navigation_check_b=False,
                   empty_roundtrip=False, roundtrip_pickup_b=False, observe_boxes=False,
                   start_at_observation=False, resume_b_parking=False, auto_pickup_b=False,
                   marker_parking_trial=0, b_view_comparison=False, resume_view_stage=None, b_marker_pick=False,
                   assume_observation=False, marker_pick_site='b', scan_guarded_turn=False, resume_a_final=None,
                   voice_roundtrip=False, stop_after_backup=False):
    """Seed AMCL from the selected start and prepare the route's Nav2 profile."""
    import math
    import yaml

    precision_b = navigation_check_b or auto_pickup_b
    supervised_a_roundtrip = (
        voice_roundtrip and auto_delivery and navigation_check_b and b_view_comparison and b_marker_pick
        and marker_pick_site == 'a' and not (stop_after_backup or start_at_observation
                                            or resume_b_parking or resume_view_stage or resume_a_final))
    waypoint_file = navigation_map.with_name(navigation_map.stem + '_waypoints.yaml')
    if not navigation_map.with_name(navigation_map.stem + '_keepout.yaml').is_file():
        raise ValueError('Navigation map requires a matching keepout mask')
    route = yaml.safe_load(waypoint_file.read_text())
    if route['frame_id'] != 'map' or route['map'] != navigation_map.name:
        raise ValueError('Waypoint file does not match the pickup map')
    waypoints = route['waypoints']
    if marker_pick_site not in ('a', 'b'):
        raise ValueError('Unknown marker pickup site')
    if marker_pick_site == 'a' and not b_marker_pick:
        raise ValueError('A requires a fresh marker pickup trial')
    if b_marker_pick and waypoints.get('pickup_' + marker_pick_site, {}).get('marker_id') != (
            23 if marker_pick_site == 'a' else 24):
        raise ValueError('Incorrect marker ID for pickup site')
    if observe_boxes or supervised_a_roundtrip:
        if observe_boxes and (not auto_delivery or not align_marker):
            raise ValueError('Observation requires auto delivery and marker alignment')
        for name, expected in (('pickup_a', 23), ('pickup_b', 24)):
            if waypoints.get(name, {}).get('marker_id') != expected:
                raise ValueError(f'{name} requires marker ID {expected} on this map')
        names = ('waiting', 'observation', 'pickup', 'pickup_b', 'delivery')
        pickup_name = 'pickup_a'
    elif empty_roundtrip:
        names = ('waiting', 'observation', 'pickup', 'delivery')
        pickup_name = 'pickup_b' if roundtrip_pickup_b else 'pickup_a'
    elif precision_b:
        names = ('waiting', 'observation', 'pickup', 'delivery') if auto_delivery else (
            'waiting', 'observation', 'pickup')
        pickup_name = 'pickup_' + marker_pick_site
    else:
        names = ('waiting', 'pickup', 'delivery') if auto_delivery else ('waiting', 'pickup')
        pickup_name = 'pickup_a' if 'pickup_a' in waypoints else 'pickup'
    poses = {
        name: [float(waypoints[pickup_name if name == 'pickup' else name][axis])
               for axis in ('x', 'y', 'yaw')]
        for name in names
    }
    if not all(math.isfinite(value) for pose in poses.values() for value in pose):
        raise ValueError('Non-finite pickup waypoint')
    if resume_b_parking and not precision_b:
        raise ValueError('Parking resume requires a B parking mode')
    if start_at_observation and not navigation_check_b:
        raise ValueError('Observation start requires the B navigation test')
    start_name = 'observation' if start_at_observation else 'waiting'
    start = poses[start_name]
    if resume_b_parking:
        from pickup_localization import b_resume_seed
        start_name = 'b_approach'
        x, y, yaw = poses['pickup']
        start = (x - .15*math.cos(yaw), y - .15*math.sin(yaw), yaw)
    if resume_view_stage is not None:
        x, y, yaw = poses['pickup']
        stage = (x - .30 * math.cos(yaw), y - .30 * math.sin(yaw))
        if (not all(map(math.isfinite, resume_view_stage))
                or math.dist(resume_view_stage[:2], stage) > .12):
            raise ValueError('Resume prior must be at the B marker staging point')
        start_name, start = 'view_stage', resume_view_stage
    if resume_a_final is not None:
        seed = tuple(resume_a_final)
        if (marker_pick_site != 'a' or not navigation_check_b or not b_marker_pick
                or not all(map(math.isfinite, seed)) or math.dist(seed[:2], poses['pickup'][:2]) > .25
                or abs(math.remainder(seed[2] - poses['pickup'][2], math.tau)) > .4):
            raise ValueError('Final resume requires a stopped pose immediately in front of A')
    elif marker_pick_site == 'a' and resume_view_stage is not None:
        if not navigation_check_b or not b_view_comparison or abs(math.remainder(start[2] - yaw, math.tau)) > .25:
            raise ValueError('A stage resume requires the stopped, box-facing pickup trial')
        seed = tuple(start)
    elif assume_observation:
        if not (start_at_observation and b_marker_pick and navigation_check_b):
            raise ValueError('Assumed start requires a marker pick trial at observation')
        seed = tuple(start)
    elif supervised_a_roundtrip:
        seed = tuple(start)
    else:
        estimate_path = directory / f'{start_name}_pose_estimate.json'
        estimate_command = [
            sys.executable, str(WORKSPACE / 'tools/navigation/estimate_waiting_pose.py'),
            '--map', str(navigation_map), '--output', str(estimate_path),
            '--near', *map(str, start), '--scans', '3' if start_at_observation or resume_b_parking or resume_view_stage else '1',
        ]
        run_pose_estimator(estimate_command, on_wait)
        report = json.loads(estimate_path.read_text())
        if resume_b_parking:
            seed = b_resume_seed(report, start, poses['pickup'])
        elif start_at_observation or resume_view_stage:
            from pickup_localization import InconsistentScans, confirmed_scan_pose
            attempts = 4 if marker_parking_trial else 2
            for index in range(attempts):
                try:
                    seed = confirmed_scan_pose(report, start)
                    break
                except InconsistentScans:
                    if index + 1 == attempts:
                        raise
                    suffix = '' if index == 0 else f'_{index + 1}'
                    estimate_path.rename(directory / f'{start_name}_inconsistent{suffix}.json')
                    run_pose_estimator(estimate_command, on_wait)
                    report = json.loads(estimate_path.read_text())
        else:
            seed = tuple(report['best'][key] for key in ('x', 'y', 'yaw'))
        yaw_delta = seed[2] - start[2]
        if (math.dist(seed[:2], start[:2]) > 0.15
                or abs(math.atan2(math.sin(yaw_delta), math.cos(yaw_delta))) > (.26 if resume_b_parking else .20)):
            raise RuntimeError(f'라이다 위치가 등록된 출발점({start_name}) 위치·방향과 일치하지 않습니다.')
    nav = yaml.safe_load(
        (WORKSPACE / 'src/eated_navigation/config/lab_home_nav2.yaml').read_text())
    # Supply the selected seed and covariance together via SetInitialPose.
    nav['amcl']['ros__parameters']['set_initial_pose'] = False
    nav['controller_server']['ros__parameters']['FollowPath'].update(
        max_speed_xy=AUTO_LINEAR_LIMIT_M_S,
        max_vel_x=AUTO_LINEAR_LIMIT_M_S,
        max_vel_theta=AUTO_ANGULAR_LIMIT_RAD_S)
    nav['velocity_smoother']['ros__parameters'].update(
        max_velocity=[AUTO_LINEAR_LIMIT_M_S, 0.0, AUTO_ANGULAR_LIMIT_RAD_S],
        min_velocity=[0.0, 0.0, -AUTO_ANGULAR_LIMIT_RAD_S])
    if precision_b or empty_roundtrip or observe_boxes:
        nav['controller_server']['ros__parameters']['progress_checker'].update(
            plugin='nav2_controller::PoseProgressChecker', required_movement_angle=.20)
    if empty_roundtrip or auto_delivery:
        # Keep the simulated Spin velocity within the downstream smoother's limit.
        nav['behavior_server']['ros__parameters'].update(
            min_rotational_vel=.06, max_rotational_vel=AUTO_ANGULAR_LIMIT_RAD_S,
            rotational_acc_lim=.60)
    if precision_b or roundtrip_pickup_b or observe_boxes:
        # Bound both errors for the 10 cm check against the registered B waypoint.
        # NavFn searches an x/y window; a corner is sqrt(2) times the tolerance away.
        planner = nav['planner_server']['ros__parameters']
        planner['planner_plugins'].append('PickupBPlanner')
        planner['PickupBPlanner'] = dict(planner['GridBased'], tolerance=.05)
        controller = nav['controller_server']['ros__parameters']
        controller['controller_plugins'].append('PickupApproach')
        controller['PickupApproach'] = {
            'plugin': 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'desired_linear_vel': .08,
            'min_approach_linear_velocity': .035,
            'approach_velocity_scaling_dist': .30,
            'lookahead_dist': .20,
            'rotate_to_heading_angular_vel': .22,
            'rotate_to_heading_min_angle': .50,
            'max_angular_accel': .60,
            'regulated_linear_scaling_min_speed': .035,
            'use_rotate_to_heading': True,
            'use_collision_detection': True,
        }
        if marker_pick_site == 'a' and (
                auto_delivery or not (start_at_observation or resume_view_stage or resume_a_final)):
            controller['controller_plugins'].append('ObservationTransit')
            controller['ObservationTransit'] = dict(
                controller['PickupApproach'], desired_linear_vel=AUTO_LINEAR_LIMIT_M_S)
        controller['goal_checker_plugins'].append('pickup_position')
        controller['pickup_position'] = {
            'plugin': 'nav2_controller::PositionGoalChecker',
            'xy_goal_tolerance': .02,
        }
        if voice_roundtrip and marker_pick_site == 'a' and b_view_comparison:
            # Face the box on arrival; a position-only goal left up to 66 deg to turn.
            controller['pickup_position'].update(
                plugin='nav2_controller::SimpleGoalChecker', yaw_goal_tolerance=.08, stateful=True)
            planner['PickupBPlanner'].update(tolerance=.02, use_final_approach_orientation=False)
        nav['behavior_server']['ros__parameters'].update(
            min_rotational_vel=.06, max_rotational_vel=.22, rotational_acc_lim=.60)
    if precision_b:
        # The guarded BackUp action uses this same smoother and mux as forward motion.
        nav['velocity_smoother']['ros__parameters']['min_velocity'][0] = -.045
        # Folded arm only. Preserve generous rear/side clearances and model the
        # asymmetric axle-to-front distance (HOME mesh projects 0.078 m forward).
        # Nav2 adds 10 mm padding to the 105 mm forward envelope.
        footprint = '[[0.105,0.26],[-0.27,0.26],[-0.27,-0.26],[0.105,-0.26]]'
        for name in ('global_costmap', 'local_costmap'):
            layer = nav[name][name]['ros__parameters']
            layer['footprint'] = footprint
            layer['footprint_padding'] = .01
        local = nav['local_costmap']['local_costmap']['ros__parameters']
        local['resolution'] = .025
        if not b_view_comparison:
            voxel = local['voxel_layer']
            voxel['observation_sources'] = 'scan box_depth depth_free_space'
            voxel['box_depth'] = {
                'topic': '/navigation/home_depth_obstacles', 'data_type': 'PointCloud2',
                'marking': True, 'clearing': False, 'min_obstacle_height': .025,
                'max_obstacle_height': .60, 'obstacle_max_range': 1.5, 'raytrace_max_range': 1.8,
            }
            # A visible floor return can clear the ray to it without marking the floor.
            # Keeping the marking height minimum on clearing rays leaves old low voxels.
            voxel['depth_free_space'] = dict(voxel['box_depth'], marking=False, clearing=True,
                                            min_obstacle_height=-.15, max_obstacle_height=1.0)
        controller['FollowPath']['critics'].append('ObstacleFootprint')
        # Slow enough that a depth update spans less than a local grid cell.
        controller['PickupApproach']['desired_linear_vel'] = .06
    if auto_delivery:
        # Allow room for the loaded CARGO pose on both costmaps.
        for name in ('global_costmap', 'local_costmap'):
            nav[name][name]['ros__parameters']['robot_radius'] = 0.28
    if b_view_comparison:
        behaviors = nav['behavior_server']['ros__parameters']
        for name in ('drive_on_heading', 'backup'):
            behaviors[name].update(acceleration_limit=.10, deceleration_limit=-.06, minimum_speed=.012)
        # Publish faster than the live 0.75 s grid-age limit during straight legs.
        local = nav['local_costmap']['local_costmap']['ros__parameters']
        local['publish_frequency'] = min(5., local['update_frequency'])
    if resume_a_final is not None:
        nav['local_costmap']['local_costmap']['ros__parameters']['eated_local_keepout'] = False
    if supervised_a_roundtrip:
        # Keep the edited mask in the global planner. The local grid uses the LDS.
        nav['local_costmap']['local_costmap']['ros__parameters']['eated_local_keepout'] = False
        for name in ('ObservationTransit', 'PickupApproach'):
            # Humble RPP checks the current footprint before its forward projection loop.
            controller[name]['max_allowed_time_to_collision_up_to_carrot'] = 0.0
        controller['PickupApproach'].update(
            desired_linear_vel=.14, regulated_linear_scaling_min_speed=.07,
            min_approach_linear_velocity=.04, rotate_to_heading_angular_vel=AUTO_ANGULAR_LIMIT_RAD_S)
        # Return to the taught XY with the arrival bearing of the path.
        planner['planner_plugins'].append('WaitingPlanner')
        planner['WaitingPlanner'] = dict(planner['GridBased'], tolerance=0., use_final_approach_orientation=True)
        controller['goal_checker_plugins'].append('waiting_position')
        controller['waiting_position'] = {
            'plugin': 'nav2_controller::PositionGoalChecker', 'xy_goal_tolerance': .10,
        }
    (directory / 'pickup_nav2.yaml').write_text(yaml.safe_dump(nav))
    parameters = {f'{name}_xy_yaw': pose for name, pose in poses.items()}
    if precision_b or roundtrip_pickup_b or observe_boxes:
        parameters['pickup_localization_map'] = str(navigation_map.resolve())
    if empty_roundtrip:
        parameters['empty_roundtrip'] = True
        parameters['roundtrip_pickup_b'] = roundtrip_pickup_b
    if observe_boxes:
        parameters['observe_boxes'] = True
        parameters['pickup_b_marker_reference'] = str(
            navigation_map.with_name(navigation_map.stem + '_b_aruco.json'))
    if auto_pickup_b:
        parameters['auto_pickup_b'] = True
    if navigation_check_b:
        parameters['navigation_check_b'] = True
        parameters['start_at_observation'] = start_at_observation
    if stop_after_backup:
        parameters['stop_after_backup'] = True
    if voice_roundtrip:
        parameters['voice_roundtrip'] = True
        parameters['arrival_timeout_sec'] = 8.0
    if supervised_a_roundtrip:
        parameters['supervised_a_roundtrip'] = True
    if b_view_comparison:
        # The backup trial skips only the initial scan fit; keep its live pose check.
        if assume_observation and not stop_after_backup:
            parameters['assume_observation'] = True
        parameters['b_view_comparison'] = True
        if b_marker_pick:
            parameters['b_marker_pick'] = True
            parameters['marker_pick_site'] = marker_pick_site
            if scan_guarded_turn:
                parameters['scan_guarded_turn'] = True
        if resume_a_final is not None:
            parameters['resume_a_final'] = True
            parameters['view_stage_start'] = list(seed)
        if resume_view_stage:
            parameters['view_stage_start'] = list(seed)
    if marker_parking_trial:
        parameters['marker_parking_trial'] = marker_parking_trial
    if resume_b_parking:
        parameters['resume_b_parking'] = True
        parameters['parking_start_xy_yaw'] = list(seed)
    if auto_delivery:
        parameters['auto_delivery'] = True
        if precision_b and marker_pick_site == 'a':
            parameters['home_nav_footprint'] = footprint
    if align_marker:
        parameters.update(yaml.safe_load(
            (WORKSPACE / 'src/control_pkg/config/pickup_marker.yaml').read_text()))
        parameters['pickup_marker_reference'] = str(
            navigation_map.with_name(navigation_map.stem + '_aruco.json'))
    (directory / 'pickup_control.yaml').write_text(yaml.safe_dump(
        {'control_node': {'ros__parameters': parameters}}))
    return seed


def write_audit_config(directory):
    """Audit profile targets with Pick disabled and existing poses."""
    import yaml
    source = WORKSPACE / 'src/control_pkg/config/control.yaml'
    config = yaml.safe_load(source.read_text())
    config['control_node']['ros__parameters']['pick_enabled'] = False
    config['control_node']['ros__parameters']['grasp_target_mode'] = 'profile'
    (directory / 'control_audit.yaml').write_text(yaml.safe_dump(config))


def write_profile_trial_config(directory):
    """Record the measured grasp configuration used for a trial run."""
    import yaml
    source = WORKSPACE / 'src/control_pkg/config/control.yaml'
    config = yaml.safe_load(source.read_text())
    parameters = config['control_node']['ros__parameters']
    parameters['grasp_target_mode'] = 'profile'
    parameters['pick_enabled'] = True
    (directory / 'control_profile_trial.yaml').write_text(yaml.safe_dump(config))


def child_environment(name):
    """Use project vision libraries only for the vision process."""
    env = os.environ.copy()
    env.pop('DISPLAY', None)
    env.pop('WAYLAND_DISPLAY', None)
    if name == 'vision':
        extra = str(WORKSPACE / '.venv/lib/python3.10/site-packages')
        env['PYTHONPATH'] = extra + os.pathsep + env.get('PYTHONPATH', '')
    return env


class Processes:
    """Own child process groups and never signal unrelated robot processes."""

    def __init__(self, directory):
        self.directory = directory
        self.children = {}
        self.logs = []

    def start(self, name, command):
        log = (self.directory / f'{name}.log').open('a')
        self.logs.append(log)
        self.children[name] = subprocess.Popen(
            command, cwd=WORKSPACE, env=child_environment(name),
            stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    def check(self):
        for name, process in self.children.items():
            code = process.poll()
            if code is not None:
                raise RuntimeError(
                    f'{name} 종료(code={code}): {self.directory / name}.log'
                )

    def interrupt(self, name):
        """Request exit without delaying cancellation of active arm goals."""
        process = self.children.get(name)
        if process is not None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def stop(self, name):
        process = self.children.pop(name, None)
        if process is None:
            return
        # Signal the entire group even if the ros2/sg parent exited first.
        for sig, timeout in ((signal.SIGINT, 10), (signal.SIGTERM, 3),
                             (signal.SIGKILL, 1)):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                break
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                process.poll()  # Reap the parent so it cannot hold the group.
                try:
                    os.killpg(process.pid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.1)
            else:
                continue
            break
        process.wait(timeout=2)

    def close(self):
        # Remove the drive publisher first; keep hardware available for cancel.
        errors = []
        for name in ('joystick', 'control', 'navigation', 'mapping', 'mux', 'vision', 'camera',
                     'moveit', 'hardware', 'joy'):
            try:
                self.stop(name)
            except Exception as exc:
                errors.append(f'{name}: {exc}')
        for log in self.logs:
            log.close()
        return errors


class Readiness:
    """Observe real ROS data/services without sending any motion goals."""

    def __init__(self, report, telemetry=None, pickup=False, mapping=False):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rclpy.qos import qos_profile_sensor_data
        from control_msgs.action import FollowJointTrajectory, GripperCommand
        from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState
        from controller_manager_msgs.srv import ListControllers
        from eated_interfaces.action import FindObject
        from eated_interfaces.msg import RobotCommand
        from moveit_msgs.action import ExecuteTrajectory, MoveGroup
        from moveit_msgs.srv import GetCartesianPath
        from sensor_msgs.msg import CameraInfo, Image, JointState, Joy
        from std_msgs.msg import String

        self.rclpy = rclpy
        self.command_type = RobotCommand
        self.node = rclpy.create_node('eated_auto_monitor')
        self.report = report
        self.telemetry = telemetry
        self.received = {}
        self.state = None
        self.state_at = 0.0
        self.controller_future = None
        self.controllers = set()
        self.last_controller_query = 0.0
        self.controller_client = self.node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        self.controller_request = ListControllers.Request
        self.actions = {
            'arm': ActionClient(self.node, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory'),
            'gripper': ActionClient(self.node, GripperCommand,
                                    '/gripper_controller/gripper_cmd'),
            'move': ActionClient(self.node, MoveGroup, '/move_action'),
            'execute': ActionClient(self.node, ExecuteTrajectory,
                                    '/execute_trajectory'),
            'find': ActionClient(self.node, FindObject, '/find_object'),
        }
        if mapping:
            from nav_msgs.msg import OccupancyGrid
            self.node.create_subscription(
                OccupancyGrid, '/map', lambda msg: self.receive('mapping', msg), 1)
        if pickup:
            from geometry_msgs.msg import PoseWithCovarianceStamped
            from lifecycle_msgs.srv import GetState
            from nav2_msgs.action import NavigateToPose
            from nav2_msgs.msg import CostmapFilterInfo
            from nav2_msgs.srv import ManageLifecycleNodes, SetInitialPose
            from nav_msgs.msg import OccupancyGrid

            self.set_amcl_pose = self.node.create_client(SetInitialPose, '/set_initial_pose')
            self.navigation_startup_request = ManageLifecycleNodes.Request
            self.navigation_managers = {
                name: self.node.create_client(
                    ManageLifecycleNodes, f'/lifecycle_manager_{name}/manage_nodes')
                for name in NAVIGATION_MANAGERS
            }
            self.keepout_services = [
                self.node.create_client(GetState, f'/{name}/get_state')
                for name in ('keepout_mask_server', 'keepout_filter_info_server')
            ]
            self.actions['navigation'] = ActionClient(
                self.node, NavigateToPose, '/navigate_to_pose')
            map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.node.create_subscription(
                CostmapFilterInfo, '/keepout_filter_info',
                lambda message: self.receive('keepout', message),
                map_qos)
            self.node.create_subscription(
                OccupancyGrid, '/keepout_mask',
                lambda message: self.receive('keepout_mask', message), map_qos)
            self.node.create_subscription(
                PoseWithCovarianceStamped, '/amcl_pose',
                lambda message: self.receive('amcl', message), 10)
        self.cartesian = self.node.create_client(
            GetCartesianPath, '/compute_cartesian_path')
        self.stop_publisher = self.node.create_publisher(
            RobotCommand, '/voice/robot_command', 10)
        self.camera_probes = {}
        for key, topic, msg_type in (
            ('joy', '/joy', Joy), ('joints', '/joint_states', JointState),
            ('rgb', '/realsense/d435i/color/image_raw', Image),
            ('depth', '/realsense/d435i/aligned_depth_to_color/image_raw',
             Image),
            ('info', '/realsense/d435i/color/camera_info', CameraInfo),
        ):
            subscription = self.node.create_subscription(
                msg_type, topic, lambda msg, key=key: self.receive(key, msg),
                qos_profile_sensor_data)
            if key in ('rgb', 'depth', 'info'):
                self.camera_probes[key] = subscription
        state_qos = QoSProfile(depth=1)
        state_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self.node.create_subscription(String, '/control/state',
                                      self.on_state, state_qos)
        self.node.create_subscription(RobotCommand, '/voice/robot_command',
                                      self.on_command, 10)
        if telemetry is not None:
            self.node.create_subscription(
                JointTrajectoryControllerState, '/arm_controller/controller_state',
                self.on_controller, qos_profile_sensor_data)
            self.node.create_subscription(
                DynamicJointState, '/dynamic_joint_states',
                self.on_dynamic, qos_profile_sensor_data)

    def release_camera_probes(self):
        """Drop startup-only full image subscriptions after the last readiness check."""
        for key, subscription in self.camera_probes.items():
            self.node.destroy_subscription(subscription)
            self.received.pop(key, None)
        self.camera_probes.clear()

    def on_controller(self, message):
        self.telemetry(dict(
            kind='controller', state=self.state, names=list(message.joint_names),
            desired=list(message.desired.positions),
            actual=list(message.actual.positions),
            velocity=list(message.actual.velocities),
            error=list(message.error.positions)))

    def on_dynamic(self, message):
        if 'battery' in message.joint_names:
            value = message.interface_values[message.joint_names.index('battery')]
            self.telemetry(dict(kind='battery', state=self.state,
                                **dict(zip(value.interface_names, value.values))))

    def receive(self, key, message):
        self.received[key] = (time.monotonic(), message)

    def fresh(self, key):
        return (key in self.received
                and time.monotonic() - self.received[key][0] < 1.0)

    def on_state(self, message):
        self.state = message.data
        self.state_at = time.monotonic()
        self.report(f'STATE: {message.data}')

    def on_command(self, message):
        self.report(f'COMMAND: {message.action} {message.target_class}')

    def spin(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def nodes(self):
        return {name for name, _ in self.node.get_node_names_and_namespaces()}

    def keepout_ready(self):
        """Require both filter metadata and the corresponding map grid."""
        if not {'keepout', 'keepout_mask'} <= self.received.keys():
            return False
        info = self.received['keepout'][1]
        mask = self.received['keepout_mask'][1]
        cells = mask.info.width * mask.info.height
        return (info.type == 0 and info.filter_mask_topic == '/keepout_mask'
                and mask.header.frame_id == 'map' and cells > 0 and len(mask.data) == cells)

    def ready(self, name):
        if name == 'mapping':
            if name not in self.received:
                return False
            grid = self.received[name][1]
            cells = grid.info.width * grid.info.height
            return (grid.header.frame_id == 'map' and cells > 0
                    and len(grid.data) == cells and max(grid.data) >= 0)
        if name == 'mux':
            return 'twist_mux' in self.nodes()
        if name == 'navigation':
            return (self.actions['navigation'].server_is_ready()
                    and self.keepout_ready() and 'amcl' in self.received)
        if name == 'joy':
            if not self.fresh('joy'):
                return False
            msg = self.received['joy'][1]
            return (len(msg.buttons) >= 4 and len(msg.axes) >= 2
                    and not any(msg.buttons)
                    and abs(msg.axes[0]) <= 0.08
                    and abs(msg.axes[1]) <= 0.08)
        if name == 'hardware':
            if self.controller_future is not None:
                if self.controller_future.done():
                    response = self.controller_future.result()
                    self.controllers = {
                        c.name for c in response.controller
                        if c.state == 'active'
                    }
                    self.controller_future = None
            if (self.controller_future is None
                    and self.controller_client.service_is_ready()
                    and time.monotonic() - self.last_controller_query > 1):
                self.last_controller_query = time.monotonic()
                self.controller_future = self.controller_client.call_async(
                    self.controller_request())
            return (
                {'arm_controller', 'gripper_controller',
                 'joint_state_broadcaster', 'diff_drive_controller'}
                <= self.controllers
                and self.fresh('joints')
                and {'joint1', 'joint2', 'joint3', 'joint4'}
                <= set(self.received['joints'][1].name)
                and self.actions['arm'].server_is_ready()
                and self.actions['gripper'].server_is_ready()
            )
        if name == 'moveit':
            return (self.actions['move'].server_is_ready()
                    and self.actions['execute'].server_is_ready()
                    and self.cartesian.service_is_ready())
        if name == 'camera':
            return all(self.fresh(key) for key in ('rgb', 'depth', 'info'))
        if name == 'vision':
            return (self.actions['find'].server_is_ready()
                    and {'vision_node2', 'hand_gesture_node',
                         'd435i_mount_tf_publisher'} <= self.nodes())
        if name == 'control':
            if self.state == 'ERROR':
                raise RuntimeError('HOME 중 ERROR/정지 발생: 자동 진행을 중단합니다.')
            return self.state == 'IDLE'
        if name == 'joystick':
            return 'total_control_node' in self.nodes()
        raise ValueError(name)

    def stop_control(self, reason='eateded shutdown'):
        message = self.command_type()
        message.action = 'stop'
        message.transcript = reason
        message.header.stamp = self.node.get_clock().now().to_msg()
        # Reliable publisher already discovered during startup. A flood of
        # stops repeatedly replaces the arm hold target with measured error.
        # Send once and allow delivery/cancellation callbacks to finish.
        self.stop_publisher.publish(message)
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            self.spin()


def monitor_joystick(observer, disconnected):
    """Latch one emergency stop per outage and keep the graph for manual recovery."""
    if observer.fresh('joy'):
        if disconnected:
            observer.report('F710 입력 복구. 스틱 중립 후 X로 HOME 복귀하세요.')
        return False
    if not disconnected:
        observer.report('F710 입력 끊김. 작업을 취소하고 재연결을 기다립니다.')
        sent_at = time.monotonic()
        observer.stop_control('F710 disconnected')
        if observer.state != 'ERROR' or observer.state_at < sent_at:
            raise RuntimeError('F710 단절 후 제어기 정지 확인 실패')
    return True


def monitor_running(observer, processes):
    """Allow an isolated ROS conversion error without skipping the joystick watchdog."""
    disconnected = False
    conversion_errors = 0
    while True:
        processes.check()
        try:
            observer.spin()
            conversion_errors = 0
        except (RuntimeError, TypeError) as exc:
            if not str(exc).startswith('Unable to convert call argument to Python object'):
                raise
            conversion_errors += 1
            if conversion_errors > 2:
                raise
            observer.report('ROS 수신 변환 오류, 다음 메시지에서 재시도\n' + traceback.format_exc())
        disconnected = monitor_joystick(observer, disconnected)


def wait_ready(name, observer, processes, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        processes.check()
        observer.spin()
        if name != 'joy' and not observer.fresh('joy'):
            raise RuntimeError('조이스틱 입력이 끊겼습니다. 자동 진행 중단.')
        if observer.ready(name):
            return
    raise RuntimeError(f'{name}: {timeout:g}초 안에 준비되지 않았습니다.')


def start_navigation(observer, processes, command, timeout, seed):
    """Start map filters, localization, and navigation in order, retrying once."""
    for attempt in range(2):
        for key in ('keepout', 'keepout_mask', 'amcl'):
            observer.received.pop(key, None)
        processes.start('navigation', command)
        deadline = time.monotonic() + timeout

        def wait_for(condition, label):
            while time.monotonic() < deadline:
                processes.check()
                observer.spin()
                if not observer.fresh('joy'):
                    raise RuntimeError('조이스틱 입력이 끊겼습니다. 자동 진행 중단.')
                if condition():
                    return
            raise NavigationStartupError(f'{label}: 준비 응답 시간 초과')

        try:
            wait_for(lambda: all(client.service_is_ready() for client in
                                 observer.keepout_services), '가상 벽 노드 검색')
            for name, client in observer.navigation_managers.items():
                wait_for(client.service_is_ready, f'{name} 관리자 검색')
                request = observer.navigation_startup_request()
                request.command = request.STARTUP
                future = client.call_async(request)
                wait_for(future.done, f'{name} 활성화')
                if not future.result().success:
                    raise NavigationStartupError(f'{name} 활성화 실패')
                if name == 'keepout':
                    wait_for(observer.keepout_ready, '가상 벽 마스크 수신')
                if name == 'localization':
                    from pickup_localization import scan_pose_request
                    wait_for(observer.set_amcl_pose.service_is_ready, 'AMCL 초기 위치 서비스')
                    request = scan_pose_request(seed, observer.node.get_clock().now().to_msg())
                    pose_future = observer.set_amcl_pose.call_async(request)
                    wait_for(pose_future.done, 'AMCL 초기 위치 적용')
                    pose_future.result()
                    wait_for(lambda: observer.fresh('amcl'), 'AMCL 위치 수신')
                observer.report(f'navigation: {name} 활성화 확인')
            wait_for(lambda: observer.ready('navigation'), '위치 추정·Nav2 준비 확인')
            return
        except NavigationStartupError as exc:
            if attempt:
                raise
            observer.report(f'navigation: {exc}. 주행 스택을 한 번 다시 시작합니다.')
            processes.stop('navigation')


def preflight(observer):
    """Reject concurrent manual launchers and verify the calibrated model."""
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        observer.spin()
    conflicts = (observer.nodes() - {'eated_auto_monitor'}) & MANAGED_NODES
    if conflicts:
        raise RuntimeError(f'기존 ROS 실행을 먼저 종료하세요: {sorted(conflicts)}')
    for path in ('best.pt', 'install/setup.bash',
                 '.venv/lib/python3.10/site-packages'):
        if not (WORKSPACE / path).exists():
            raise RuntimeError(f'필수 파일 없음: {WORKSPACE / path}')
    for path in ('/dev/input/js0', '/dev/ttyACM0'):
        if not Path(path).exists():
            raise RuntimeError(f'장치 없음: {path}')
    subprocess.run(
        ['/usr/bin/python3',
         str(WORKSPACE / 'tools/vision_eval/ensure_calibrated_model.py'),
         '--directory', str(WORKSPACE / 'log/measured_model_20261111')],
        check=True, timeout=30,
    )


def parse_args(argv=None):
    """Resolve the default voice round trip and any explicitly selected trial."""
    parser = argparse.ArgumentParser(
        description='Jetson 기본 실행: 대기 → 음성 요청 → A/B 상자 선택 → 파지 → 전달 → 대기 복귀')
    parser.add_argument('--dry-run', action='store_true',
                        help='실행 순서만 출력; ROS/하드웨어를 시작하지 않음')
    parser.add_argument('--timeout', type=float, default=90,
                        help='단계별 준비 제한 시간(초, 기본 90)')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--local-pick', action='store_true',
                      help='기존 수동 주행·파지 모드 (Nav2 미사용)')
    mode.add_argument('--recognition-audit', action='store_true',
                      help='인식 기록만 수행: Pick 비활성, HOME/인식 자세 이동은 있음')
    mode.add_argument('--grasp-profile-trial', action='store_true',
                      help='이번 실행만 물체별 파지 프로필로 Pick 시험')
    mode.add_argument('--reviewed-approach-plan', type=Path,
                      help='검토한 접근 전용 계획: 시작 시 대기, 명시적 서비스로 1회 실행')
    mode.add_argument('--auto-pickup', action='store_true',
                      help='등록된 대기 위치에서 픽업까지 Nav2로 이동한 뒤 파지')
    mode.add_argument('--auto-pickup-b', action='store_true',
                      help='대기 → 확인 위치에서 콜라 B 판별 → B 정밀 정차·파지 → CARGO 대기')
    mode.add_argument('--auto-delivery', action='store_true',
                      help='대기 → 콜라 픽업 → 전달 위치까지 자율주행')
    mode.add_argument('--a-backup-trial', action='store_true',
                      help='확인 위치 → A 콜라 파지 → 12cm 후진 후 CARGO 정지, B로 현장 인계')
    mode.add_argument('--a-delivery-roundtrip', action='store_true',
                      help='대기 → 확인 위치에서 요청 물체의 A/B 상자 선택 → 파지 → 전달 → 대기 복귀')
    mode.add_argument('--navigation-check-b', action='store_true',
                      help='명시적 서비스 요청으로 대기 → 확인 → 픽업 B 주행만 시험')
    marker_mode = parser.add_mutually_exclusive_group()
    marker_mode.add_argument('--a-marker-pick', action='store_true',
                             help='대기 위치에서 출발해 확인 위치에서 A(ID 23) 판별 후 정차·콜라 파지')
    marker_mode.add_argument('--b-marker-pick', action='store_true',
                             help='B 마커 접근 후 정차한 자리에서 콜라 파지·상승')
    marker_mode.add_argument('--b-view-comparison', action='store_true',
                        help='B 정면 마커 접근 후 HOME·인식 자세에서 콜라 검출 비교')
    parser.add_argument('--marker-parking-trial', type=int, choices=(1, 2, 3, 4),
                        help='확인 위치에서 B 마커 주차 비교 회차')
    mode.add_argument('--empty-roundtrip', nargs='?', const='a', choices=('a', 'b'),
                      help='빈 집게로 대기 → 확인 → 픽업(a 기본, b 선택) → 전달 → 대기 주행')
    mode.add_argument('--manual-demo', action='store_true',
                      help='촬영용 수동 주행: 음성 예약 → 선택적 LB 상자 확인 → A 파지 → 전달')
    mode.add_argument('--stationary-pick', action='store_true',
                      help='바퀴를 잠그고 음성 명령으로 즉시 파지한 뒤 손바닥 신호로 전달')
    mode.add_argument('--mapping', action='store_true',
                      help='Cartographer 새 지도 작성과 빠른 F710 수동 주행')
    mode.add_argument('--marker-view-audit', action='store_true',
                      help='정차 상태에서 ArUco 촬영 자세와 콜라 인식 자세 시험')
    parser.add_argument('--observe-boxes', action='store_true',
                        help='자동 전달에서 확인 위치의 콜라로 A/B를 선택하고 마커로 정렬')
    parser.add_argument('--align-marker', action='store_true',
                        help='픽업에 ArUco 정렬 추가')
    origin = parser.add_mutually_exclusive_group()
    origin.add_argument('--resume-b-parking', action='store_true',
                        help='정지 라이다로 확인한 B 진입 구간에서 마지막 주차만 재시험')
    origin.add_argument('--start-at-observation', action='store_true',
                        help='B 시험을 등록된 확인 위치에서 바로 시작')
    origin.add_argument('--resume-a-final', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='A 정차점에서 콜라 거리로 짧게 전진. 로컬 가상벽만 시험 중 제외')
    origin.add_argument('--resume-view-stage', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='방금 정지한 B 정면 접근점에서 라이다 재확인 후 이어가기')
    parser.add_argument('--navigation-map', type=Path,
                        help='같은 폴더에 마스크·위치 파일이 있는 지도 YAML')
    parser.add_argument('--assume-observation', action='store_true',
                        help='확인 위치 출발 시험에서 스캔 대조를 생략하고 등록된 위치·방향으로 AMCL 초기화')
    parser.add_argument('--coke-reach-trial', action='store_true',
                        help='바퀴 고정, 콜라 접근·파지 연속 경로를 계획한 뒤 실행')
    parser.add_argument('--scan-guarded-turn', action='store_true',
                        help='A 정면 제자리 회전만 실시간 라이다와 오도메트리로 제어')
    args = parser.parse_args(argv)
    # Only common options may accompany an implicit round trip. A standalone
    # trial modifier must still pass its own mode validation below.
    common_options = {'dry_run', 'timeout', 'navigation_map'}
    if not any(value for key, value in vars(args).items() if key not in common_options):
        args.a_delivery_roundtrip = True
    if args.a_backup_trial and (args.resume_a_final or args.a_marker_pick):
        parser.error('--a-backup-trial selects its own observation start and A target')
    if args.a_delivery_roundtrip or args.a_backup_trial:
        if (args.start_at_observation or args.resume_view_stage
                or args.resume_b_parking or args.marker_parking_trial
                or args.b_marker_pick or args.b_view_comparison or args.align_marker or args.observe_boxes):
            parser.error('The selected A route already defines its own start and marker mode')
        args.start_at_observation = args.a_backup_trial
        args.a_marker_pick = args.navigation_check_b = args.auto_delivery = True
        args.scan_guarded_turn = args.scan_guarded_turn or args.a_backup_trial or bool(args.resume_a_final)
    if args.scan_guarded_turn and not args.a_marker_pick:
        parser.error('--scan-guarded-turn requires --a-marker-pick')
    if args.resume_a_final and not args.a_marker_pick:
        parser.error('--resume-a-final requires --navigation-check-b --a-marker-pick')
    if args.a_marker_pick:
        if not args.navigation_check_b:
            parser.error('--a-marker-pick requires --navigation-check-b')
        args.b_marker_pick = True
    if args.coke_reach_trial and not args.stationary_pick:
        parser.error('--coke-reach-trial requires --stationary-pick')
    if args.assume_observation and not (args.navigation_check_b and args.b_marker_pick and args.start_at_observation):
        parser.error('--assume-observation requires --navigation-check-b --b-marker-pick --start-at-observation')
    if args.b_marker_pick:
        args.b_view_comparison = True
    if args.resume_view_stage and not args.b_view_comparison:
        parser.error('--resume-view-stage requires --b-view-comparison')
    if args.b_view_comparison and (not args.navigation_check_b or args.marker_parking_trial or args.resume_b_parking):
        parser.error('--b-view-comparison requires standalone --navigation-check-b')
    if args.marker_parking_trial and not (args.navigation_check_b and args.start_at_observation):
        parser.error('--marker-parking-trial requires --navigation-check-b --start-at-observation')
    if args.resume_b_parking and not (args.navigation_check_b or args.auto_pickup_b):
        parser.error('Parking resume requires --navigation-check-b or --auto-pickup-b')
    if args.start_at_observation and not args.navigation_check_b:
        parser.error('The selected start requires --navigation-check-b')
    route_test = args.navigation_check_b or args.empty_roundtrip
    args.navigation_enabled = bool(args.auto_pickup or args.auto_pickup_b or args.auto_delivery or route_test)
    if args.align_marker and not (args.auto_pickup or args.auto_delivery):
        parser.error('--align-marker requires --auto-pickup or --auto-delivery')
    if args.observe_boxes and not args.auto_delivery:
        parser.error('--observe-boxes requires --auto-delivery')
    args.navigation_map = (args.navigation_map or (
        WORKSPACE / 'maps/lab_remap_01.yaml' if route_test or args.observe_boxes or args.auto_pickup_b else PICKUP_MAP
    )).expanduser().resolve()
    if not 0 < args.timeout <= 600:
        parser.error('--timeout must be between 0 and 600 seconds')
    if args.navigation_enabled and not args.dry_run:
        navigation_map = args.navigation_map
        for path in (navigation_map,
                     navigation_map.with_name(navigation_map.stem + '_keepout.yaml'),
                     navigation_map.with_name(navigation_map.stem + '_waypoints.yaml')):
            if not path.is_file():
                parser.error(f'주행 설정 파일 없음: {path}')
    return args


def main():
    args = parse_args()
    navigation_map = args.navigation_map
    navigation_enabled = args.navigation_enabled
    if args.dry_run:
        import shlex
        audit = WORKSPACE / 'log/AUDIT_RUN' if args.recognition_audit else None
        profile = (WORKSPACE / 'log/PROFILE_TRIAL_RUN'
                   if args.grasp_profile_trial else None)
        pickup = WORKSPACE / 'log/PICKUP_RUN' if navigation_enabled else None
        for name, command in stages(audit, args.reviewed_approach_plan, profile, pickup,
                                    navigation_map, marker_view_audit=args.marker_view_audit,
                                    mapping=args.mapping, manual_demo=args.manual_demo,
                                    stationary_pick=args.stationary_pick, coke_reach_trial=args.coke_reach_trial,
                                    scan_guarded_turn=args.scan_guarded_turn):
            print(f'{name}: {shlex.join(command)}')
        print('command/state: 위 터미널과 monitor.log에 통합 표시')
        print('control: 접근 서비스 대기' if args.reviewed_approach_plan else
              '주의: 실제 실행 시 control 단계에서 기존 HOME 동작 실행')
        print('주의: 공급 하드웨어 드라이버는 종료 시에도 자체 복귀/집게 초기화 수행')
        return 0

    (WORKSPACE / 'log').mkdir(exist_ok=True)
    lock = (WORKSPACE / 'log/eateded.lock').open('w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('eateded가 이미 실행 중입니다.', file=sys.stderr)
        return 1
    directory = (WORKSPACE / 'log'
                 / datetime.now().strftime('eateded_%Y%m%d_%H%M%S_%f'))
    directory.mkdir()
    if args.recognition_audit:
        write_audit_config(directory)
    if args.grasp_profile_trial:
        write_profile_trial_config(directory)
    processes = Processes(directory)
    observer = None
    result = 0
    interrupted = False
    received_signal = None

    def interrupt(signum, frame):
        nonlocal interrupted, received_signal
        if not interrupted:
            received_signal = signal.Signals(signum).name
            interrupted = True
            raise KeyboardInterrupt

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)

    with (directory / 'monitor.log').open('w', buffering=1) as monitor, \
            (directory / 'telemetry.jsonl').open('w', buffering=1) as telemetry:
        def report(message):
            line = f'[{datetime.now():%H:%M:%S}] {message}'
            monitor.write(line + '\n')
            try:
                print(line, flush=True)
            except (BrokenPipeError, OSError):
                pass  # SSH may have disconnected; cleanup must still run.

        try:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
            started = time.monotonic()

            def record(data):
                telemetry.write(json.dumps(dict(
                    elapsed=time.monotonic() - started, **data)) + '\n')

            observer = Readiness(report, record, pickup=navigation_enabled, mapping=args.mapping)
            if args.stationary_pick:
                report('제자리 파지 시연 | 바퀴 잠금 · 음성으로 파지 · 손바닥으로 전달')
            if args.manual_demo:
                from rcl_interfaces.msg import Log

                def demo_message(msg):
                    if msg.name == 'control_node' and msg.msg.startswith('촬영 |'):
                        report(msg.msg)

                observer.node.create_subscription(Log, '/rosout', demo_message, 10)
                report('촬영 모드: F710 수동 주행, LB 상자 판별, A 파지, B 또는 손바닥 전달')
            report(f'감독 프로세스 pid={os.getpid()}, ppid={os.getppid()}, '
                   f'sid={os.getsid(0)}')
            report(f'로그: {directory}')
            report('접근 전용 실행: 제어기는 이동 없이 서비스 요청을 기다립니다.'
                   if args.reviewed_approach_plan else
                   '자동 실행: 팔이 HOME으로 움직입니다. 주변을 비우고 F710을 준비하세요.')
            report('공급 드라이버는 종료 시에도 자체 복귀/집게 초기화를 수행합니다.')
            preflight(observer)
            if args.recognition_audit:
                report('인식 기록 모드: 물체 인식 후 집지 않고 HOME으로 복귀합니다.')
            if args.grasp_profile_trial:
                report('프로필 파지 시험: 물체 인식 후 실제 팔·집게를 움직입니다.')

            def monitor_localization():
                processes.check()
                observer.spin()
                if not observer.fresh('joy'):
                    raise RuntimeError('조이스틱 입력이 끊겼습니다. 자동 진행 중단.')

            for name, command in stages(directory if args.recognition_audit else None,
                                        args.reviewed_approach_plan,
                                        directory if args.grasp_profile_trial else None,
                                        directory if navigation_enabled else None,
                                        navigation_map, marker_view_audit=args.marker_view_audit,
                                        mapping=args.mapping, manual_demo=args.manual_demo,
                                        stationary_pick=args.stationary_pick, coke_reach_trial=args.coke_reach_trial,
                                    scan_guarded_turn=args.scan_guarded_turn):
                if name == 'navigation':
                    if args.resume_a_final:
                        report('직전 A 정차 좌표로 초기화합니다. 마지막 전진은 콜라를 다시 관측해 계산합니다.')
                    elif args.a_marker_pick and args.resume_view_stage:
                        report('직전 A 접근점의 정차 좌표로 초기화하고 ID 23을 재관측합니다.')
                    elif args.assume_observation:
                        report('이번 시험은 등록된 확인 위치로 초기화합니다.')
                    elif args.a_delivery_roundtrip:
                        report('A/B 왕복: 사용자가 맞춘 대기 위치·방향으로 AMCL을 초기화합니다.')
                    else:
                        report('정지 라이다로 등록된 출발 위치를 확인합니다.')
                    seed = prepare_pickup(directory, auto_delivery=args.auto_delivery,
                                   navigation_map=navigation_map, align_marker=args.align_marker or args.observe_boxes,
                                   on_wait=monitor_localization,
                                   navigation_check_b=args.navigation_check_b, auto_pickup_b=args.auto_pickup_b,
                                   start_at_observation=args.start_at_observation,
                                   resume_b_parking=args.resume_b_parking,
                                   empty_roundtrip=bool(args.empty_roundtrip),
                                   roundtrip_pickup_b=args.empty_roundtrip == 'b',
                                   observe_boxes=args.observe_boxes,
                                   marker_parking_trial=args.marker_parking_trial,
                                   b_view_comparison=args.b_view_comparison,
                                   resume_view_stage=args.resume_view_stage, b_marker_pick=args.b_marker_pick,
                                   assume_observation=args.assume_observation,
                                   marker_pick_site='a' if args.a_marker_pick else 'b',
                                   scan_guarded_turn=args.scan_guarded_turn, resume_a_final=args.resume_a_final,
                                   voice_roundtrip=args.a_backup_trial or (
                                       args.a_delivery_roundtrip and not args.resume_a_final),
                                   stop_after_backup=args.a_backup_trial)
                # Do not start HOME with stale or pressed joystick inputs.
                if name == 'control':
                    wait_ready('joy', observer, processes, args.timeout)
                    dependencies = ('hardware', 'moveit') if args.mapping else (
                        'hardware', 'moveit', 'camera', 'vision')
                    for dependency in dependencies:
                        wait_ready(dependency, observer, processes,
                                   args.timeout)
                report(f'{name}: 시작 / 준비 확인 중')
                if name == 'navigation':
                    start_navigation(observer, processes, command, args.timeout, seed)
                else:
                    processes.start(name, command)
                    wait_ready(name, observer, processes, args.timeout)
                report(f'{name}: 준비 완료')
            if args.auto_pickup_b or args.navigation_check_b:
                observer.release_camera_probes()
            report('전체 실행 완료. Ctrl+C로 작업 취소 후 종료합니다.')
            if args.a_backup_trial:
                report('확인 위치에서 /navigation/start_a_backup_trial 호출 대기')
            monitor_running(observer, processes)
        except KeyboardInterrupt:
            report(f'종료 요청을 받았습니다. 신호={received_signal or "KeyboardInterrupt"}')
        except Exception as exc:
            result = 1
            report(f'실행 실패: {exc}\n{traceback.format_exc()}')
        finally:
            # Ignore repeated termination signals during bounded cleanup.
            interrupted = True
            report('실행한 프로세스를 정리합니다. 하드웨어는 마지막에 종료합니다.')
            try:
                processes.interrupt('joystick')
                if observer is not None and 'control' in processes.children:
                    observer.stop_control()
            except Exception as exc:
                result = 1
                report(f'종료 중 정지 요청 오류: {exc}')
            finally:
                errors = processes.close()
                if errors:
                    result = 1
                    report(f'프로세스 종료 확인 필요: {errors}')
                if observer is not None:
                    observer.node.destroy_node()
                    observer.rclpy.shutdown()
            report('종료 완료.')
    lock.close()
    return result


if __name__ == '__main__':
    sys.exit(main())
