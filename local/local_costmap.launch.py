
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    nav_share = get_package_share_directory('k9_ros2_nav')

    params_file = os.path.join(
        nav_share,
        'config',
        'local_costmap.yaml'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    costmap = Node(
        package='nav2_costmap_2d',
        executable='nav2_costmap_2d',
        namespace='local_costmap',
        name='costmap',
        output='screen',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='local_costmap_lifecycle_manager',
        output='screen',
        parameters=[{
            'autostart': True,
            'node_names': ['/local_costmap/costmap'],
            'bond_timeout': 0.0,
            'attempt_respawn_reconnection': False,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),
        costmap,
        lifecycle_manager,
    ])
