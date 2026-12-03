"""Display stored map, keepout and waypoints independently of the driving stack."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def review_nodes(context):
    """Use separate display topics so the live localization map has one source."""
    path = Path(LaunchConfiguration('map').perform(context)).expanduser().resolve()
    nodes = []
    for name, filename in [('physical_map', path),
                           ('keepout', path.with_name(path.stem + '_keepout.yaml'))]:
        nodes.append(Node(
            package='nav2_map_server', executable='map_server', namespace='waypoint_review',
            name=name, parameters=[{'yaml_filename': str(filename), 'topic_name': name,
                                    'frame_id': 'map'}]))
    nodes.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        namespace='waypoint_review', name='review_manager',
        parameters=[{'autostart': True, 'node_names': ['physical_map', 'keepout']}]))
    nodes.append(Node(
        package='eated_navigation', executable='waypoint_markers.py',
        arguments=[str(path.with_name(path.stem + '_waypoints.yaml'))]))
    return nodes


def generate_launch_description():
    """Launch the read-only waypoint review."""
    return LaunchDescription([DeclareLaunchArgument('map'), OpaqueFunction(function=review_nodes)])
