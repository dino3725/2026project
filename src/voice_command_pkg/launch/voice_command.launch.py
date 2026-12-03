"""Launch the laptop voice command node."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from voice_command_pkg.terminal_view import TerminalView


def generate_launch_description() -> LaunchDescription:
    """Build the voice command launch description."""
    default_config = os.path.join(
        get_package_share_directory('voice_command_pkg'),
        'config',
        'voice_command.yaml',
    )
    config_argument = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Voice command node parameter YAML file',
    )
    dashboard = sys.stdout.isatty() and os.environ.get('TERM') != 'dumb'
    console_env = {
        'RCUTILS_COLORIZED_OUTPUT': '0',
        'RCUTILS_CONSOLE_OUTPUT_FORMAT': '[{severity}] [{time}] [{name}]: {message}',
    }
    voice_node = Node(
        package='voice_command_pkg',
        executable='voice_command_node',
        name='voice_command_node',
        output={'both': 'log'} if dashboard else 'screen',
        emulate_tty=not dashboard,
        additional_env=console_env if dashboard else {},
        parameters=[LaunchConfiguration('config_file')],
    )
    actions = [config_argument]
    if dashboard:
        view = TerminalView(sys.stdout)
        actions.append(RegisterEventHandler(OnProcessIO(
            target_action=voice_node, on_stdout=view.receive, on_stderr=view.receive,
        )))
    return LaunchDescription([*actions, voice_node])
