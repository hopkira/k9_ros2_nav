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
        DeclareLaunchArgument(
            'forward_occlusion_enabled',
            default_value='true',
            description='Mask the measured real forward LD06 blind wedge.',
        ),
        DeclareLaunchArgument(
            'forward_occlusion_start_deg',
            default_value='-58.7',
            description='Forward occlusion sector start (deg, base_laser CCW).',
        ),
        DeclareLaunchArgument(
            'forward_occlusion_end_deg',
            default_value='47.6',
            description='Forward occlusion sector end (deg, base_laser CCW).',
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
                'forward_occlusion_enabled': ParameterValue(
                    LaunchConfiguration('forward_occlusion_enabled'),
                    value_type=bool,
                ),
                'forward_occlusion_start_deg': ParameterValue(
                    LaunchConfiguration('forward_occlusion_start_deg'),
                    value_type=float,
                ),
                'forward_occlusion_end_deg': ParameterValue(
                    LaunchConfiguration('forward_occlusion_end_deg'),
                    value_type=float,
                ),
            }],
        ),
    ])
