"""Check installed-style launch configuration without starting a ROS process."""

from pathlib import Path
import runpy
import sys
from unittest.mock import patch

import pytest

pytest.importorskip('launch_ros')
from launch import LaunchContext  # noqa: E402


@pytest.mark.parametrize('custom', [False, True])
def test_launch_selects_authenticated_defaults_or_explicit_config(custom):
    package = Path(__file__).resolve().parents[1]
    config = package / 'config'
    context = LaunchContext()
    override = config / 'audio_stop_diagnostic.yaml'
    if custom:
        context.launch_configurations['config_file'] = str(override)
    with patch('launch_ros.actions.Node') as node:
        # Import the launch file while the process action is replaced.
        launch = runpy.run_path(str(package / 'launch' / 'voice_command.launch.py'))
        with patch.object(sys.stdout, 'isatty', return_value=False):
            for action in launch['generate_launch_description']().entities:
                action.execute(context)
        names = [path.name for path in node.call_args.kwargs['parameters']]
    expected = [override.name] if custom else ['voice_command.yaml', 'speaker_development.yaml']
    assert names == expected
