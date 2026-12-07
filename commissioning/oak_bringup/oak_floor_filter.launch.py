"""Launch the OAK-D floor filter."""

import sys
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
        ),

        ExecuteProcess(
            cmd=[
                sys.executable,
                str(Path(__file__).with_name('floor_filter.py')),
                '--ros-args',
                '--params-file',
                str(Path(__file__).with_name('floor_filter.yaml')),
                '-p',
                ['use_sim_time:=', LaunchConfiguration('use_sim_time')],
            ],
            additional_env={
                'OPENBLAS_NUM_THREADS': '1',
                'OMP_NUM_THREADS': '1',
            },
            output='screen',
        ),
    ])
