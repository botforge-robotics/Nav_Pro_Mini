#!/usr/bin/env python3
"""Launch Raspberry Pi 9-DOF BNO055 IMU Fusion & Calibration Action Server."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('navpromini_controller')
    default_params = os.path.join(pkg, 'config', 'imu_fusion.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='navpromini_controller',
            executable='imu_fusion_node',
            name='navpromini_imu_fusion',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
