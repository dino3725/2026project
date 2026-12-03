"""Launch the always-visible vision frontend and eye-in-hand mount TF."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

import yaml

from vision_pkg.camera_mount_config import load_camera_mount


def generate_launch_description():
    """Build the VisionNode2 launch description."""
    config_path = (
        get_package_share_directory('vision_pkg') + '/config/vision2.yaml'
    )
    mount = load_camera_mount(
        get_package_share_directory('vision_pkg') + '/config/camera_mount.yaml'
    )

    with open(config_path) as stream:
        defaults = yaml.safe_load(stream)['vision_node2']['ros__parameters']

    model_path = LaunchConfiguration('model_path')
    publish_mount_tf = LaunchConfiguration('publish_camera_mount_tf')

    declared_arguments = [
        DeclareLaunchArgument(
            'airpod_top_plane_audit',
            default_value=str(defaults.get('airpod_top_plane_audit', False)).lower()),
        DeclareLaunchArgument(
            'observation_output_directory',
            default_value=defaults.get('observation_output_directory', '')),
        DeclareLaunchArgument(
            'localization_mode', default_value=defaults.get('localization_mode', 'candidate')),
        DeclareLaunchArgument(
            'model_path',
            default_value='',
            description='Absolute or user-relative path to the YOLO model',
        ),
        DeclareLaunchArgument(
            'publish_camera_mount_tf',
            default_value='true',
            description='Publish end_effector_link to d435i_link static TF',
        ),
        DeclareLaunchArgument('camera_mount_x', default_value=mount['x']),
        DeclareLaunchArgument('camera_mount_y', default_value=mount['y']),
        DeclareLaunchArgument('camera_mount_z', default_value=mount['z']),
        DeclareLaunchArgument('camera_mount_roll', default_value=mount['roll']),
        DeclareLaunchArgument('camera_mount_pitch', default_value=mount['pitch']),
        DeclareLaunchArgument('camera_mount_yaw', default_value=mount['yaw']),
        DeclareLaunchArgument(
            'camera_mount_parent_frame',
            default_value='end_effector_link',
        ),
        DeclareLaunchArgument(
            'camera_mount_child_frame',
            default_value='d435i_link',
        ),
    ]

    vision_node = Node(
        package='vision_pkg',
        executable='vision_node2',
        name='vision_node2',
        output='screen',
        parameters=[config_path, {
            'model_path': model_path,
            'airpod_top_plane_audit': ParameterValue(
                LaunchConfiguration('airpod_top_plane_audit'), value_type=bool),
            'observation_output_directory': ParameterValue(
                LaunchConfiguration('observation_output_directory'), value_type=str),
            'localization_mode': ParameterValue(
                LaunchConfiguration('localization_mode'), value_type=str),
        }],
    )

    hand_gesture_node = Node(
        package='vision_pkg',
        executable='hand_gesture_node',
        name='hand_gesture_node',
        output='screen',
        parameters=[config_path],
    )

    camera_mount_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='d435i_mount_tf_publisher',
        output='screen',
        condition=IfCondition(publish_mount_tf),
        arguments=[
            '--x',
            LaunchConfiguration('camera_mount_x'),
            '--y',
            LaunchConfiguration('camera_mount_y'),
            '--z',
            LaunchConfiguration('camera_mount_z'),
            '--roll',
            LaunchConfiguration('camera_mount_roll'),
            '--pitch',
            LaunchConfiguration('camera_mount_pitch'),
            '--yaw',
            LaunchConfiguration('camera_mount_yaw'),
            '--frame-id',
            LaunchConfiguration('camera_mount_parent_frame'),
            '--child-frame-id',
            LaunchConfiguration('camera_mount_child_frame'),
        ],
    )

    return LaunchDescription(
        declared_arguments + [camera_mount_tf, vision_node, hand_gesture_node]
    )
