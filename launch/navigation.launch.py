import os
import tempfile
from pathlib import Path

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _deep_merge(base, overlay):
    """Merge overlay into base in place; dictionaries merge, everything else replaces."""
    for key, value in (overlay or {}).items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_merge(base[key], value)
        else:
            base[key] = value
    return base


def _resolve_lattice_paths(params, lattice_dir):
    """Make committed lattice paths relocatable (Docker, renamed workspaces)."""
    for value in params.values():
        if not isinstance(value, dict):
            continue
        configured = value.get('lattice_filepath')
        if isinstance(configured, str):
            candidate = Path(lattice_dir) / Path(configured).name
            if not Path(configured).is_file() and candidate.is_file():
                value['lattice_filepath'] = str(candidate)
        _resolve_lattice_paths(value, lattice_dir)


def _set_use_sim_time(params, use_sim_time):
    """Apply one clock choice to every node section, including costmap sub-nodes."""
    for value in params.values():
        if not isinstance(value, dict):
            continue
        node_params = value.get('ros__parameters')
        if isinstance(node_params, dict):
            node_params['use_sim_time'] = use_sim_time
        _set_use_sim_time(value, use_sim_time)


def _as_bool(value):
    return str(value).strip().lower() in ('1', 'true', 'yes', 'on')


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('k9_ros2_nav'),
        'config'
    )
    lattice_dir = os.path.join(config, 'lattice')

    def load(name):
        with open(os.path.join(config, name)) as f:
            return yaml.safe_load(f) or {}

    def launch_setup(context):
        params = load('navigation.yaml')
        params['bt_navigator']['ros__parameters'][
            'default_nav_to_pose_bt_xml'
        ] = os.path.join(
            config,
            'navigate_no_recovery.xml'
        )

        params.update(load('global_costmap.yaml'))

        # Reuse K9's existing standalone costmap parameters,
        # but adapt its node name for Controller Server.
        local = load('local_costmap.yaml')
        local_params = local['local_costmap']['costmap']
        params['local_costmap'] = {
            'local_costmap': local_params
        }

        overlay_path = LaunchConfiguration('params_file').perform(context).strip()
        if overlay_path:
            path = Path(overlay_path).expanduser()
            if not path.is_file():
                raise RuntimeError(
                    f'Nav2 parameter overlay not found: {overlay_path}'
                )
            with path.open() as f:
                overlay = yaml.safe_load(f) or {}
            if not isinstance(overlay, dict):
                raise RuntimeError(
                    f'Nav2 parameter overlay must be a YAML mapping: {overlay_path}'
                )
            _deep_merge(params, overlay)

        # Resolve after the overlay so a selected lattice file also relocates.
        _resolve_lattice_paths(params, lattice_dir)

        use_sim_time = _as_bool(
            LaunchConfiguration('use_sim_time').perform(context)
        )
        _set_use_sim_time(params, use_sim_time)

        # This pilot configuration uses a generated combined YAML.
        fd, params_file = tempfile.mkstemp(
            prefix='k9_nav2_',
            suffix='.yaml'
        )

        with os.fdopen(fd, 'w') as f:
            yaml.safe_dump(params, f, sort_keys=False)

        common = [params_file]

        nodes = [
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                output='screen',
                parameters=common,
            ),

            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                output='screen',
                parameters=common,
                remappings=[
                    ('cmd_vel', '/k9/nav2/commissioning_raw'),
                ],
            ),

            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                output='screen',
                parameters=common,
            ),

            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                output='screen',
                parameters=common,
                remappings=[
                    ('cmd_vel', '/k9/nav2/commissioning_behavior'),
                ],
            ),

            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                output='screen',
                parameters=common,
                remappings=[
                    ('cmd_vel', '/k9/nav2/commissioning_raw'),
                    ('cmd_vel_smoothed',
                     '/cmd_vel_nav'),
                ],
            ),

            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='navigation_lifecycle_manager',
                output='screen',
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'node_names': [
                        'planner_server',
                        'controller_server',
                        'behavior_server',
                        'velocity_smoother',
                        'bt_navigator',
                    ],
                }],
            ),
        ]

        return nodes

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),
        DeclareLaunchArgument(
            'params_file',
            default_value='',
            description=(
                'Optional Nav2 parameter overlay merged over the generated '
                'navigation configuration. Use it for platform, site or '
                'tuning overrides instead of editing committed defaults.'
            ),
        ),
        OpaqueFunction(function=launch_setup),
    ])
