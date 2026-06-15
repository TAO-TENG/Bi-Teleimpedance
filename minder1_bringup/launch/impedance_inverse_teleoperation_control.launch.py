# Copyright (c) 2024. SOTA Robotics (HK) Limited.

import os
import xacro
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from datetime import datetime

import yaml

import tempfile

from launch.actions import ExecuteProcess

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
    drake_xacro_args = {"ee_id": "franka_umi", "has_wrench_sensor": "false", "right_angle_adapter": "true"}
    drake_description = xacro.process_file(drake_xacro_filepath, mappings=drake_xacro_args).toprettyxml(indent="  ")

    srdf_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "config", "minder1_franka_hand_tilted_mounting.srdf"
    )
    robot_description_semantic = open(srdf_filepath, "r").read()

    robot_urdf_filepath_left = os.path.join(
        get_package_share_directory("minder1_description"), "urdf", "minder1_tilted_mounting_left.urdf"
    )

    robot_urdf_filepath_right = os.path.join(
        get_package_share_directory("minder1_description"), "urdf", "minder1_tilted_mounting_right.urdf"
    )

    left_follower_gripper_params = os.path.join(
        get_package_share_directory("minder1_bringup"), "config", "left_follower_gripper_params.yaml"
    )

    right_follower_gripper_params = os.path.join(
        get_package_share_directory("minder1_bringup"), "config", "right_follower_gripper_params.yaml"
    )

    follower_left_config_filepath = os.path.join(get_package_share_directory("minder1_description"), "config", "minder1_follower_left.yaml")
    follower_right_config_filepath = os.path.join(get_package_share_directory("minder1_description"), "config", "minder1_follower_right.yaml")
    leader_left_config_filepath = os.path.join(get_package_share_directory("minder1_description"), "config", "minder1_leader_left.yaml")
    leader_right_config_filepath = os.path.join(get_package_share_directory("minder1_description"), "config", "minder1_leader_right.yaml")
    variable_impedance_config_filepath = os.path.join(get_package_share_directory("minder1_description"), "config", "variable_impedance.yaml")
    biceps_curl_config_filepath = os.path.join(get_package_share_directory("minder1_description"), "config", "biceps_curl.yaml")


    robot_ip_parameter_name = "robot_ip"
    arm_id_parameter_name = "arm_id"

    control_type_parameter_name = "control_type"
    end_effector_type_parameter_name = "end_effector_type"
    discount_factors_parameter_name = "discount_factors"
    gripper_joint_names_parameter_name = "gripper_joint_names"
    robot_description_parameter_name = "robot_description"
    drake_description_urdf_parameter_name = "robot_description_urdf"
    drake_description_parameter_name = "drake_description"
    high_freq_topics_parameter_name = "high_freq_topics"
    low_freq_topics_parameter_name = "low_freq_topics"
    high_freq_topic_size_parameter_name = "high_freq_topic_size"
    low_freq_topic_size_parameter_name = "low_freq_topic_size"
    # External wrench sensor params
    use_wrench_sensor_parameter_name = "use_wrench_sensor"
    wrench_sensor_ip_parameter_name = "wrench_sensor_ip"
    variable_impedance_type_parameter_name = "variable_impedance_type"

    pose_frame_id_parameter_name = "pose_frame_id"

    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)
    use_wrench_sensor = LaunchConfiguration(use_wrench_sensor_parameter_name)

    # GUI 窗口控制参数
    enable_main_window = LaunchConfiguration('enable_main_window')
    enable_position_error_display = LaunchConfiguration('enable_position_error_display')
    enable_force_display = LaunchConfiguration('enable_force_display')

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

    arm_configs = {
        "left_arm": "left_arm",
        "right_arm": "right_arm",
        "left_leader_arm": "left_arm",
        "right_leader_arm": "right_arm",
    }

    robot_node_names = [f"/{ns}" for ns, arm_id in arm_configs.items()]

    record_name = "test"
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    record_folder = f"/home/clover/record/minder1/{record_name}_{timestamp}"

    # 直接在 launch 中创建文件夹
    os.makedirs(record_folder, exist_ok=True)


    # key_publisher 终端
    key_publisher_terminal = ExecuteProcess(
        cmd=[
            'xterm', '-title', 'Key Publisher',
            '-geometry', '80x24+1000+100',
            '-e', 'ros2 run minder1_franka_interface key_publisher_node'
        ],
        output='screen',
        name='key_publisher_terminal'
    )

    # launch 关闭时自动清理
    cleanup_on_shutdown = RegisterEventHandler(
        OnShutdown(
            on_shutdown=[
                ExecuteProcess(
                    cmd=['pkill', '-f', 'key_publisher_node'],
                    output='screen'
                )
            ]
        )
    )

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
                    # left_gripper_params,
                    # left_follower_gripper_params,
                    follower_left_config_filepath,
                    variable_impedance_config_filepath,
                    # biceps_curl_config_filepath,
                    {
                        robot_ip_parameter_name: "192.168.0.103",
                        arm_id_parameter_name: "left_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.113",
                        control_type_parameter_name: "impedance_control",
                        end_effector_type_parameter_name: 'None',
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_urdf_parameter_name : robot_urdf_filepath_left,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],

                        "experiment_type": "teleoperation",  # 指定实验类型 biceps_curl teleoperation
                        variable_impedance_type_parameter_name: "adaptive", # high_constant， tele_follower_constant, adaptive, tele_leader_constant, constant, free_drag
                        "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
                        "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
                        "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
                        "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
                        "inertia_tcp": [1.0, 1.0, 1.0, 0.1, 0.1, 0.1],
                        "start_tcp_position": [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.4, 0.3, 1.0],
                        "end_tcp_position": [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.4, 0.3, 1.0],
                        "Y_axis_bias": 0.1,
                        'record_folder': record_folder,
                    }
                ],
                output="screen",
            ),

            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="right_arm",
                parameters=[
                    # right_gripper_params,
                    # right_follower_gripper_params,
                    follower_right_config_filepath,
                    variable_impedance_config_filepath,
                    # biceps_curl_config_filepath,
                    {
                        robot_ip_parameter_name: "192.168.0.104",
                        arm_id_parameter_name: "right_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.114",
                        control_type_parameter_name: "impedance_control",
                        end_effector_type_parameter_name: 'None',
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_urdf_parameter_name : robot_urdf_filepath_right,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],

                        "experiment_type": "teleoperation",  # 指定实验类型 biceps_curl teleoperation
                        variable_impedance_type_parameter_name: "adaptive", # high_constant， tele_follower_constant, adaptive, tele_leader_constant, constant, free_drag
                        "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
                        "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
                        "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
                        "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
                        "inertia_tcp": [1.0, 1.0, 1.0, 0.1, 0.1, 0.1],
                        "start_tcp_position": [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.4, 0.3, 1.0],
                        "end_tcp_position": [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.4, 0.3, 1.0],
                        "Y_axis_bias": -0.1,
                        'record_folder': record_folder,
                    }
                ],
                output="screen",
            ),

            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="left_leader_arm",
                parameters=[
                    left_follower_gripper_params,
                    leader_left_config_filepath,
                    variable_impedance_config_filepath,
                    # biceps_curl_config_filepath,
                    {
                        robot_ip_parameter_name: "192.168.0.101",
                        arm_id_parameter_name: "left_arm",
                        control_type_parameter_name: "impedance_control",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_urdf_parameter_name : robot_urdf_filepath_left,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],

                        "experiment_type": "teleoperation",  # 指定实验类型 biceps_curl teleoperation
                        variable_impedance_type_parameter_name: "adaptive", # high_constant， tele_follower_constant, adaptive, tele_leader_constant, constant, free_drag
                        "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
                        "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
                        "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
                        "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
                        "inertia_tcp": [8.0, 8.0, 8.0, 0.3, 0.3, 0.3],
                        "start_tcp_position": [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.3, 0.3, 1.0],
                        "end_tcp_position": [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.3, 0.3, 1.0],
                        "Y_axis_bias": -0.1,
                        'record_folder': record_folder,
                    }
                ],
                output="screen",
            ),

            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="right_leader_arm",
                parameters=[
                    right_follower_gripper_params,
                    leader_right_config_filepath,
                    variable_impedance_config_filepath,
                    # biceps_curl_config_filepath,
                    {
                        robot_ip_parameter_name: "192.168.0.102",
                        arm_id_parameter_name: "right_arm",
                        control_type_parameter_name: "impedance_control",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_urdf_parameter_name : robot_urdf_filepath_right,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],

                        "experiment_type": "teleoperation",  # 指定实验类型 biceps_curl teleoperation
                        variable_impedance_type_parameter_name: "adaptive", # high_constant， tele_follower_constant, adaptive, tele_leader_constant, constant, free_drag
                        "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
                        "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
                        "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
                        "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
                        "inertia_tcp": [8.0, 8.0, 8.0, 0.3, 0.3, 0.3],
                        "start_tcp_position": [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.3, 0.3, 1.0],
                        "end_tcp_position": [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.3, 0.3, 1.0],
                        "Y_axis_bias": 0.1,
                        'record_folder': record_folder,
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
                        "source_cartesian_pose_topics": [
                            "/left_leader_arm/control_interface/tcp_pose",
                            "/right_leader_arm/control_interface/tcp_pose",
                            "/left_arm/control_interface/tcp_pose",
                            "/right_arm/control_interface/tcp_pose",
                        ],
                        "target_cartesian_pose_topics": [
                            "/left_arm/control_interface/external_pose_commands",
                            "/right_arm/control_interface/external_pose_commands",
                            "/left_leader_arm/control_interface/external_pose_commands",
                            "/right_leader_arm/control_interface/external_pose_commands",
                        ],

                        "source_wrench_topics": [
                            # "/left_leader_arm/control_interface/tcp_wrench",
                            # "/right_leader_arm/control_interface/tcp_wrench",
                            "/left_arm/control_interface/tcp_wrench",
                            "/right_arm/control_interface/tcp_wrench",
                            "/left_leader_arm/control_interface/tcp_velocity",
                            "/right_leader_arm/control_interface/tcp_velocity",
                            "/left_arm/control_interface/tcp_velocity",
                            "/right_arm/control_interface/tcp_velocity",
                        ],
                        "target_wrench_topics": [
                            # "/left_arm/control_interface/tcp_cmd_wrench",
                            # "/right_arm/control_interface/tcp_cmd_wrench",
                            "/left_leader_arm/control_interface/tcp_cmd_wrench",
                            "/right_leader_arm/control_interface/tcp_cmd_wrench",
                            "/left_arm/control_interface/tcp_cmd_velocity",
                            "/right_arm/control_interface/tcp_cmd_velocity",
                            "/left_leader_arm/control_interface/tcp_cmd_velocity",
                            "/right_leader_arm/control_interface/tcp_cmd_velocity",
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

            # Node(
            #     package="rviz2",
            #     executable="rviz2",
            #     name="rviz2",
            #     arguments=["--display-config", rviz_file],
            #     parameters=[{"robot_description_semantic": robot_description_semantic}],
            # ),

            key_publisher_terminal,
            cleanup_on_shutdown,


            # ========== GUI 窗口控制参数 ==========
            DeclareLaunchArgument(
                'enable_main_window',
                default_value='true',
                description='Enable main control window'
            ),
            DeclareLaunchArgument(
                'enable_position_error_display',
                default_value='false',
                description='Enable position error display window'
            ),
            DeclareLaunchArgument(
                'enable_force_display',
                default_value='false',
                description='Enable force display window'
            ),

            Node(
                package="minder1_franka_interface",
                executable="ros_qt_node",
                name="ros_qt_node",
                output="screen",
                parameters=[{
                    "robot_node_names": robot_node_names,

                    # 主窗口
                    'enable_main_window': enable_main_window,

                    # 位置误差显示参数
                    'enable_position_error_display': enable_position_error_display,
                    'position_error_robots': ['right_leader_arm', 'left_leader_arm'],
                    'position_error_topic_suffix': 'position_error',
                    'position_error_max_range': 0.06,
                    'position_error_window_title': 'Dual Arm Position Error',

                    # 力显示参数
                    'enable_force_display': enable_force_display,
                    'force_display_robots': ['left_leader_arm', 'right_leader_arm'],
                    'force_display_topic_suffix': 'control_interface/tcp_wrench',
                    'force_display_max_force': 50.0,
                    'force_display_max_torque': 10.0,
                    'force_display_window_title': 'Dual Arm Force Monitor',

                    # 窗口布局
                    'window_layout': 'horizontal',
                    'window_spacing': 20,
                }],
            ),
        ]
    )
