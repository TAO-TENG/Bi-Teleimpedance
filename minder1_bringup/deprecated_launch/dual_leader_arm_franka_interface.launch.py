# Copyright (c) 2024. SOTA Robotics (HK) Limited.

import os
import xacro
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    franka_xacro_filepath = os.path.join(get_package_share_directory(
        'minder1_description'), 'robots', 'minder1.urdf.xacro')
    robot_description = xacro.process_file(franka_xacro_filepath).toprettyxml(indent='  ')

    srdf_filepath = os.path.join(get_package_share_directory('minder1_description'), 'config',
                                 'minder1_franka_hand.srdf')
    robot_description_semantic = open(srdf_filepath, 'r').read()

    robot_ip_parameter_name = 'robot_ip'
    arm_id_parameter_name = 'arm_id'
    control_type_parameter_name = 'control_type'
    end_effector_type_parameter_name = 'end_effector_type'
    discount_factors_parameter_name = 'discount_factors'
    gripper_joint_names_parameter_name = 'gripper_joint_names'
    robot_description_parameter_name = 'robot_description'
    high_freq_topics_parameter_name = 'high_freq_topics'

    control_type = LaunchConfiguration(control_type_parameter_name)
    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)

    rviz_file = os.path.join(
        get_package_share_directory("minder1_description"),
        "rviz",
        "visualize_minder1.rviz",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            control_type_parameter_name,
            default_value='joint_positions',
            description='Robot control type, could be: joint_positions, joint_torques, cartesian_pose'),

        DeclareLaunchArgument(
            end_effector_type_parameter_name,
            default_value='franka_gripper',
            description='End-effector type. Could be franka_gripper, or none., None means the robot is loaded '
                        'without an end-effector.'),
        DeclareLaunchArgument(
            discount_factors_parameter_name,
            default_value='[0.15, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4]',
            description='A factor between (0, 1] indicating the reduction ratio wrt the maximum joint velocity.'),

        Node(
            package='minder1_franka_interface',
            executable='minder1_franka_interface',
            namespace='left_arm',
            parameters=[{robot_ip_parameter_name: '192.168.0.103',
                         arm_id_parameter_name: 'left_arm',
                         control_type_parameter_name: control_type,
                         end_effector_type_parameter_name: end_effector_type,
                         discount_factors_parameter_name: discount_factors,
                         robot_description_parameter_name: robot_description,
                         gripper_joint_names_parameter_name: ["left_finger_1", "left_finger_2"]}],
            output='screen',
        ),
        Node(
            package='minder1_franka_interface',
            executable='minder1_franka_interface',
            namespace='right_arm',
            parameters=[{robot_ip_parameter_name: '192.168.0.104',
                         arm_id_parameter_name: 'right_arm',
                         control_type_parameter_name: control_type,
                         end_effector_type_parameter_name: end_effector_type,
                         discount_factors_parameter_name: discount_factors,
                         robot_description_parameter_name: robot_description,
                         gripper_joint_names_parameter_name: ["right_finger_1", "right_finger_2"]}],
            output='screen',
        ),
        Node(
            package='minder1_franka_interface',
            executable='minder1_msg_helper',
            parameters=[{high_freq_topics_parameter_name: [
                "/left_arm/control_interface/joint_states", "/right_arm/control_interface/joint_states"
            ]}],
            output='screen',
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[
                {"robot_description": robot_description}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["--display-config", rviz_file],
            parameters=[{'robot_description_semantic': robot_description_semantic}],
        ),
    ])
