# Copyright (c) 2024. SOTA Robotics (HK) Limited.

import os
import xacro
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_xacro_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "robots", "minder1_tilted_mounting.urdf.xacro"
    )
    # Define arguments to pass to xacro
    robot_xacro_args = {"ee_id": "franka_umi", "has_wrench_sensor": "false", "right_angle_adapter": "true"}
    robot_description = xacro.process_file(robot_xacro_filepath, mappings=robot_xacro_args).toprettyxml(indent="  ")

    # Robot description tailored for Drake
    drake_xacro_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "robots", "minder1_drake_tilted_mounting.urdf.xacro"
    )
    drake_xacro_args = {"ee_id": "franka_fixed", "has_wrench_sensor": "false", "right_angle_adapter": "true"}
    drake_description = xacro.process_file(drake_xacro_filepath, mappings=drake_xacro_args).toprettyxml(indent="  ")

    srdf_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "config", "minder1_franka_hand_tilted_mounting.srdf"
    )
    robot_description_semantic = open(srdf_filepath, "r").read()

    robot_ip_parameter_name = "robot_ip"
    arm_id_parameter_name = "arm_id"

    control_type_parameter_name = "control_type"
    end_effector_type_parameter_name = "end_effector_type"
    discount_factors_parameter_name = "discount_factors"
    gripper_joint_names_parameter_name = "gripper_joint_names"
    robot_description_parameter_name = "robot_description"
    drake_description_parameter_name = "drake_description"
    high_freq_topics_parameter_name = "high_freq_topics"
    low_freq_topics_parameter_name = "low_freq_topics"
    high_freq_topic_size_parameter_name = "high_freq_topic_size"
    low_freq_topic_size_parameter_name = "low_freq_topic_size"
    # External wrench sensor params
    use_wrench_sensor_parameter_name = "use_wrench_sensor"
    wrench_sensor_ip_parameter_name = "wrench_sensor_ip"

    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)
    use_wrench_sensor = LaunchConfiguration(use_wrench_sensor_parameter_name)

    rviz_file = os.path.join(
        get_package_share_directory("minder1_description"),
        "rviz",
        "visualize_minder1.rviz",
    )

    left_gripper_params = os.path.join(
        get_package_share_directory("minder1_bringup"), "config", "left_gripper_params.yaml"
    )

    right_gripper_params = os.path.join(
        get_package_share_directory("minder1_bringup"), "config", "right_gripper_params.yaml"
    )

    high_freq_topics = [
        "/left_arm/control_interface/joint_states",
        "/right_arm/control_interface/joint_states",
    ]

    low_freq_topics = [
        "/left_arm/franka_gripper_interface/joint_states",
        "/right_arm/franka_gripper_interface/joint_states",
    ]
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                end_effector_type_parameter_name,
                default_value="franka_gripper",
                description="End-effector type. Could be franka_gripper, or none., None means the robot is loaded "
                "without an end-effector.",
            ),
            DeclareLaunchArgument(
                discount_factors_parameter_name,
                default_value="[0.15, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4]",
                description="A factor between (0, 1] indicating the reduction ratio wrt the maximum joint velocity.",
            ),
            DeclareLaunchArgument(
                use_wrench_sensor_parameter_name,
                default_value="false",
                description="True if the wrench sensor is to be used. False when doing calibration.",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="left_arm",
                parameters=[
                    left_gripper_params,
                    {
                        robot_ip_parameter_name: "192.168.0.101",
                        arm_id_parameter_name: "left_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.111",
                        control_type_parameter_name: "joint_positions",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],
                    }
                ],
                output="screen",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="right_arm",
                parameters=[
                    right_gripper_params,
                    {
                        robot_ip_parameter_name: "192.168.0.102",
                        arm_id_parameter_name: "right_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.112",
                        control_type_parameter_name: "joint_positions",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],
                    }
                ],
                output="screen",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="left_leader_arm",
                parameters=[
                    {
                        robot_ip_parameter_name: "192.168.0.103",
                        arm_id_parameter_name: "left_arm",
                        control_type_parameter_name: "leader_arm_control",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],
                    }
                ],
                output="screen",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="right_leader_arm",
                parameters=[
                    {
                        robot_ip_parameter_name: "192.168.0.104",
                        arm_id_parameter_name: "right_arm",
                        control_type_parameter_name: "leader_arm_control",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],
                    }
                ],
                output="screen",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_msg_helper",
                parameters=[
                    {
                        high_freq_topics_parameter_name: high_freq_topics,
                        low_freq_topics_parameter_name: low_freq_topics,
                        "source_joint_state_topics": [
                            "/left_leader_arm/control_interface/joint_states",
                            "/right_leader_arm/control_interface/joint_states",
                        ],
                        "target_joint_state_topics": [
                            "/left_arm/control_interface/joint_commands",
                            "/right_arm/control_interface/joint_commands",
                        ],
                        "source_wrench_topics": [
                            "/left_arm/control_interface/external_wrench",
                            "/right_arm/control_interface/external_wrench",
                        ],
                        "target_wrench_topics": [
                            "/left_leader_arm/control_interface/external_wrench_commands",
                            "/right_leader_arm/control_interface/external_wrench_commands",
                        ],
                        high_freq_topic_size_parameter_name: len(high_freq_topics),
                        low_freq_topic_size_parameter_name: len(low_freq_topics),
                    }
                ],
                output="screen",
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["--display-config", rviz_file],
                parameters=[{"robot_description_semantic": robot_description_semantic}],
            ),
        ]
    )
