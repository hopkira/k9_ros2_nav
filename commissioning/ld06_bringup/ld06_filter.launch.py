"""Start only the filter when the LD06 driver is already running."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'self_return_range_m',
            default_value='0.20',
            description='LD06 self-return cutoff (m) applied to /scan.',
        ),
        Node(
            package='k9_ros2_nav',
            executable='ld06_filter',
            name='ld06_range_filter',
            output='screen',
            parameters=[{
                'minimum_range': ParameterValue(
                    LaunchConfiguration('self_return_range_m'),
                    value_type=float,
                ),
            }],
        ),
    ])
