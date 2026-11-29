from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('k9_ros2_nav')) / 'config'
    return LaunchDescription([
        Node(package='k9_ros2_nav', executable='watch_handover'),
        Node(package='k9_ros2_nav', executable='drive_safety_gate'),
        Node(package='twist_mux', executable='twist_mux', name='twist_mux',
             parameters=[str(config / 'command_mux.yaml')],
             remappings=[('cmd_vel_out', '/k9/mux/cmd_vel')]),
        Node(package='nav2_collision_monitor', executable='collision_monitor',
             name='collision_monitor', parameters=[str(config / 'drive_collision.yaml')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='collision_lifecycle_manager',
             parameters=[{'autostart': True, 'node_names': ['collision_monitor']}]),
    ])
