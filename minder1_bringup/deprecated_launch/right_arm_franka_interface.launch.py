# Copyright (c) 2024. SOTA Robotics (HK) Limited.

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    robot_ip_parameter_name = 'robot_ip'
    arm_id_parameter_name = 'arm_id'
    wrench_sensor_ip_parameter_name = 'wrench_sensor_ip'
    control_type_parameter_name = 'control_type'
    end_effector_type_parameter_name = 'end_effector_type'
    discount_factors_parameter_name = 'discount_factors'

    gripper_joint_names_parameter_name = 'gripper_joint_names'

    robot_ip = LaunchConfiguration(robot_ip_parameter_name)
    arm_id = LaunchConfiguration(arm_id_parameter_name)
    wrench_sensor_ip = LaunchConfiguration(wrench_sensor_ip_parameter_name)
    control_type = LaunchConfiguration(control_type_parameter_name)
    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)
    gripper_joint_names = LaunchConfiguration(gripper_joint_names_parameter_name)

    return LaunchDescription([
        DeclareLaunchArgument(
            robot_ip_parameter_name,
            default_value="192.168.0.102",
            description='Hostname or IP address of the robot.'),
        DeclareLaunchArgument(
            arm_id_parameter_name,
            default_value='right_arm',
            description='ID of the arm used. Supported values: left_arm, right_arm'),
        DeclareLaunchArgument(
            wrench_sensor_ip_parameter_name,
            default_value="192.168.0.112",
            description='IP address of the SRI 6-axis wrench sensor.'),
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
        DeclareLaunchArgument(
            gripper_joint_names_parameter_name,
            default_value='["right_arm_finger_joint1", "right_arm_finger_joint2"]',
            description='Gripper joint names'),

        Node(
            package='minder1_franka_interface',
            executable='minder1_franka_interface',
            namespace='right_arm',
            parameters=[{robot_ip_parameter_name: robot_ip,
                         arm_id_parameter_name: arm_id,
                         wrench_sensor_ip_parameter_name: wrench_sensor_ip,
                         control_type_parameter_name: control_type,
                         end_effector_type_parameter_name: end_effector_type,
                         discount_factors_parameter_name: discount_factors,
                         gripper_joint_names_parameter_name: gripper_joint_names}],
            output='screen',
        ),
    ])
