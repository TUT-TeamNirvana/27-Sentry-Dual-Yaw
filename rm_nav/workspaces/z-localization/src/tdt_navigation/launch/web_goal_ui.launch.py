"""Launch the LAN 2D occupancy grid goal selection web frontend."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('tdt_navigation'))
    defaults = {
        'web_config': str(share / 'config' / 'web_ui.yaml'),
        'config_file': str(share / 'config' / 'runtime.yaml'),
        'site_file': '',
        'map_file': '',
        'host': '',
        'port': '',
        'use_sim_time': 'false',
    }

    def setup(context):
        arg = lambda name: LaunchConfiguration(name).perform(context)
        sim_str = arg('use_sim_time').lower()
        if sim_str not in ('true', 'false'):
            raise ValueError('use_sim_time must be true/false')
        sim = sim_str == 'true'

        cli_args = [
            '--web-config', arg('web_config'),
            '--config-file', arg('config_file'),
        ]
        if arg('site_file'):
            cli_args.extend(['--site-file', arg('site_file')])
        if arg('map_file'):
            cli_args.extend(['--map-file', arg('map_file')])
        if arg('host'):
            cli_args.extend(['--host', arg('host')])
        if arg('port'):
            cli_args.extend(['--port', arg('port')])

        return [
            Node(
                package='tdt_navigation',
                executable='web_goal_ui.py',
                name='tdt_navigation_web_ui',
                output='screen',
                arguments=cli_args,
                parameters=[{'use_sim_time': sim}],
            )
        ]

    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        OpaqueFunction(function=setup),
    ])
