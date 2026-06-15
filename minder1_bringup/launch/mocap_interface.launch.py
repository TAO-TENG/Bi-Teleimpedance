# Copyright (c) 2024. SOTA Robotics (HK) Limited.

import os
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.events import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='minder1_franka_interface',
            executable='minder1_mocap_helper',
            parameters=[{}],
            output='screen',
        ),
    ])
