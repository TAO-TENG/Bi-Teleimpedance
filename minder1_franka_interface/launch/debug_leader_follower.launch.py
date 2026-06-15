# Copyright (c) 2024. SOTA Robotics (HK) Limited.

import os
import xacro
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    robot_xacro_filepath = os.path.join(get_package_share_directory(
        'minder1_description'), 'robots', 'minder1.urdf.xacro')
    robot_xacro_args = {'ee_id': 'franka_umi', 'wrench_sensor': 'true'}
    robot_description = xacro.process_file(robot_xacro_filepath, mappings=robot_xacro_args).toprettyxml(indent='  ')

    srdf_filepath = os.path.join(get_package_share_directory('minder1_description'), 'config',
                                 'minder1_franka_hand.srdf')
    robot_description_semantic = open(srdf_filepath, 'r').read()

    robot_ip_parameter_name = 'robot_ip'
    arm_id_parameter_name = 'arm_id'
    wrench_sensor_ip_parameter_name = 'wrench_sensor_ip'
    control_type_parameter_name = 'control_type'
    end_effector_type_parameter_name = 'end_effector_type'
    discount_factors_parameter_name = 'discount_factors'
    gripper_joint_names_parameter_name = 'gripper_joint_names'
    robot_description_parameter_name = 'robot_description'
    high_freq_topics_parameter_name = 'high_freq_topics'
    low_freq_topics_parameter_name = 'low_freq_topics'

    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)

    rviz_file = os.path.join(
        get_package_share_directory("minder1_description"),
        "rviz",
        "visualize_minder1.rviz",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            end_effector_type_parameter_name,
            default_value='franka_gripper',
            description='End-effector type. Could be franka_gripper, or none., None means the robot is loaded '
                        'without an end-effector.'),
        DeclareLaunchArgument(
            discount_factors_parameter_name,
            default_value='[0.15, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4]',
            description='A factor between (0, 1] indicating the reduction ratio wrt the maximum joint velocity.'),

        # Use left arm as follower arm, right arm as leader arm
        Node(
            package='minder1_franka_interface',
            executable='minder1_franka_interface',
            namespace='left_arm',
            parameters=[{robot_ip_parameter_name: '192.168.0.101',
                         arm_id_parameter_name: 'left_arm',
                         wrench_sensor_ip_parameter_name: '192.168.0.111',
                         control_type_parameter_name: 'joint_positions',
                         end_effector_type_parameter_name: end_effector_type,
                         discount_factors_parameter_name: discount_factors,
                         robot_description_parameter_name: robot_description,
                         gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"]}],
            output='screen',
        ),
        Node(
            package='minder1_franka_interface',
            executable='minder1_franka_interface',
            namespace='right_arm',
            parameters=[{robot_ip_parameter_name: '192.168.0.102',
                         arm_id_parameter_name: 'right_arm',
                         control_type_parameter_name: 'joint_torques',
                         end_effector_type_parameter_name: end_effector_type,
                         discount_factors_parameter_name: discount_factors,
                         robot_description_parameter_name: robot_description,
                         gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"]}],
            output='screen',
        ),
        Node(
            package='minder1_franka_interface',
            executable='minder1_msg_helper',
            parameters=[{
                high_freq_topics_parameter_name: ["/left_arm/control_interface/joint_states",
                                                  "/right_arm/control_interface/joint_states"],
                low_freq_topics_parameter_name: ["/left_arm/franka_gripper_interface/joint_states",
                                                 "/right_arm/franka_gripper_interface/joint_states"],
                'source_joint_state_topics': ['/right_arm/control_interface/joint_states'],
                'target_joint_state_topics': ['/left_arm/control_interface/joint_commands'],
                'source_wrench_topics': ['/left_arm/control_interface/external_wrench'],
                'target_wrench_topics': ['/right_arm/control_interface/external_wrench_commands'],
            }],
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
