# Copyright (c) 2024. SOTA Robotics (HK) Limited.
# !/usr/bin/env python3
# Check and change the topics needed to be recorded before launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    motion_only = LaunchConfiguration("motion_topics_only").perform(context)

    default_topics = [
        # "/left_arm/control_interface/joint_states",
        # "/left_arm/franka_gripper_interface/state",
        # "/left_arm/control_interface/pose",
        # "/left_arm/control_interface/sensor_ee_wrench_to_link0",
        "/right_arm/control_interface/joint_states",
        "/right_arm/franka_gripper_interface/state",
        "/right_arm/control_interface/pose",
        "/right_arm/control_interface/sensor_ee_wrench_to_link0",
        "/gemini_336l_2/color/image_raw/compressed",
        "/gemini_336l_2/depth/image_raw/compressedDepth",
        # "/left_arm/camera_1/camera/image_raw/compressed",
        "/right_arm/camera_1/camera/image_raw/compressed",
        "/gemini_336l_2/depth/points",
    ]

    motion_topics = [
        # "/left_arm/control_interface/joint_states",
        # "/left_arm/franka_gripper_interface/state",
        "/right_arm/control_interface/joint_states",
        "/right_arm/franka_gripper_interface/state",
    ]

    topics_to_use = (
        motion_topics if motion_only.lower() in ["true", "1"] else default_topics
    )

    node = Node(
        package="minder1_franka_interface",
        executable="minder1_gripper_helper",
        parameters=[{"topics_to_record": topics_to_use}],
        output="screen",
    )

    return [node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "motion_topics_only",
                default_value="false",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
