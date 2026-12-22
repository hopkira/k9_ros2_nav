from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('k9_ros2_nav')) / 'config'
    use_sim_time = {
        'use_sim_time': ParameterValue(
            LaunchConfiguration('use_sim_time'), value_type=bool
        ),
    }
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use the Gazebo /clock when running in simulation.',
        ),
        DeclareLaunchArgument(
            'collision_config',
            default_value=str(config / 'drive_collision.yaml'),
            description='Collision Monitor YAML configuration file.',
        ),
        DeclareLaunchArgument(
            'collision_scan_input_topic',
            default_value='/scan',
            description=(
                'Input LaserScan for the Collision Monitor follow-target '
                'masking filter.'
            ),
        ),
        DeclareLaunchArgument(
            'collision_scan_output_topic',
            default_value='/k9/safety_scan',
            description='Filtered LaserScan topic consumed by Collision Monitor.',
        ),
        DeclareLaunchArgument(
            'gate_startup_timeout_s',
            default_value='2.0',
            description=(
                'Seconds the drive safety gate waits for first protective '
                'input before latching; motion remains blocked meanwhile.'
            ),
        ),
        Node(package='k9_ros2_nav', executable='watch_handover',
             parameters=[use_sim_time]),
        Node(package='k9_ros2_nav', executable='drive_safety_gate',
             parameters=[use_sim_time, {
                 'startup_timeout_s': ParameterValue(
                     LaunchConfiguration('gate_startup_timeout_s'),
                     value_type=float,
                 ),
             }]),
        Node(package='k9_ros2_nav', executable='collision_scan_filter',
             name='collision_scan_filter',
             parameters=[use_sim_time, {
                 'input_scan_topic': LaunchConfiguration(
                     'collision_scan_input_topic'
                 ),
                 'output_scan_topic': LaunchConfiguration(
                     'collision_scan_output_topic'
                 ),
             }]),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux',
             parameters=[str(config / 'command_mux.yaml'), use_sim_time],
             remappings=[('cmd_vel_out', '/k9/mux/cmd_vel')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor',
             parameters=[LaunchConfiguration('collision_config'), use_sim_time]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='collision_lifecycle_manager',
             parameters=[
                 {'autostart': True, 'node_names': ['collision_monitor']},
                 use_sim_time,
             ]),
    ])
