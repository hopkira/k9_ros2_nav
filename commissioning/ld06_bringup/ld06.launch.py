"""K9 LD06 commissioning: raw and filtered scans; robot description owns sensor TF."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'self_return_range_m',
            default_value='0.20',
            description=(
                'LD06 returns closer than this (m) are masked as NaN in /scan; '
                '/scan_raw is preserved.'
            ),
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
        ComposableNodeContainer(
            name='ld06_container', namespace='',
            package='rclcpp_components', executable='component_container_isolated',
            output='screen',
            composable_node_descriptions=[ComposableNode(
                package='ldlidar_component', plugin='ldlidar::LdLidarComponent',
                name='ldlidar_node',
                parameters=[str(Path(__file__).with_name('ld06.yaml'))],
                remappings=[('/ldlidar_node/scan', '/scan_raw')],
                extra_arguments=[{'use_intra_process_comms': True}],
            )],
        ),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='ld06_lifecycle_manager', output='screen',
             parameters=[{'autostart': True, 'node_names': ['ldlidar_node'],
                          'bond_timeout': 5.0}]),
    ])
