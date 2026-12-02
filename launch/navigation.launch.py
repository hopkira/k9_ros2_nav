import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('k9_ros2_nav'),
        'config'
    )

    def load(name):
        with open(os.path.join(config, name)) as f:
            return yaml.safe_load(f) or {}

    params = load('navigation.yaml')
    params['bt_navigator']['ros__parameters'][
        'default_nav_to_pose_bt_xml'
    ] = os.path.join(
        os.path.expanduser('~/k9_ws/src/k9_ros2_nav/config'),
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

    # This pilot configuration uses a generated combined YAML.
    fd, params_file = tempfile.mkstemp(
        prefix='k9_nav2_',
        suffix='.yaml'
    )

    with os.fdopen(fd, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)

    sim_time = LaunchConfiguration('use_sim_time')

    common = [
        params_file,
        {'use_sim_time': sim_time},
    ]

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
                'use_sim_time': sim_time,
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

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),
        *nodes,
    ])
