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

from launch.actions import ExecuteProcess


def bi_tele_params(role, inbound, outbound, apply_map, frame_id="tcp"):
    """Flatten a bi_teleoperation config block into dotted ROS params.

    Args:
        role: "leader" or "follower"
        inbound: list of dicts {name, type, topic}
        outbound: list of dicts {name, type, topic, source}
        apply_map: dict with optional keys pose/velocity/wrench/stiffness/damping → inbound channel name
        frame_id: string used as outbound msg frame_id

    Returns:
        flat dict suitable for the `parameters=[...]` slot of a Node
    """
    p = {
        "bi_teleoperation.role": role,
        "bi_teleoperation.frame_id": frame_id,
        "bi_teleoperation.inbound_channels": [c["name"] for c in inbound],
        "bi_teleoperation.outbound_channels": [c["name"] for c in outbound],
    }
    for c in inbound:
        base = f"bi_teleoperation.inbound.{c['name']}"
        p[f"{base}.type"] = c["type"]
        p[f"{base}.topic"] = c["topic"]
    for c in outbound:
        base = f"bi_teleoperation.outbound.{c['name']}"
        p[f"{base}.type"] = c["type"]
        p[f"{base}.topic"] = c["topic"]
        p[f"{base}.source"] = c["source"]
    for key in ("pose", "velocity", "wrench", "stiffness", "damping"):
        p[f"bi_teleoperation.apply.{key}"] = apply_map.get(key, "")
    return p


def generate_launch_description():
    robot_xacro_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "robots", "minder1_tilted_mounting.urdf.xacro"
    )
    robot_xacro_args = {"ee_id": "franka_umi", "has_wrench_sensor": "false", "right_angle_adapter": "true"}
    robot_description = xacro.process_file(robot_xacro_filepath, mappings=robot_xacro_args).toprettyxml(indent="  ")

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
    # bi_tele 用独立的 variable_impedance yaml，与原 teleoperation 解耦
    variable_impedance_config_filepath = os.path.join(get_package_share_directory("minder1_bringup"), "config", "variable_impedance_bi_tele.yaml")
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
    use_wrench_sensor_parameter_name = "use_wrench_sensor"
    wrench_sensor_ip_parameter_name = "wrench_sensor_ip"
    variable_impedance_type_parameter_name = "variable_impedance_type"

    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)
    use_wrench_sensor = LaunchConfiguration(use_wrench_sensor_parameter_name)

    enable_main_window = LaunchConfiguration('enable_main_window')
    enable_position_error_display = LaunchConfiguration('enable_position_error_display')
    enable_force_display = LaunchConfiguration('enable_force_display')

    arm_configs = {
        "left_arm": "left_arm",
        "right_arm": "right_arm",
        "left_leader_arm": "left_arm",
        "right_leader_arm": "right_arm",
    }
    robot_node_names = [f"/{ns}" for ns, _ in arm_configs.items()]

    record_name = "bi_tele"
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    record_folder = f"/home/clover/ros2_ws/record/minder1/{record_name}_{timestamp}"
    os.makedirs(record_folder, exist_ok=True)

    # ============================================================
    # bi_teleoperation channel topology
    # ------------------------------------------------------------
    # Topic naming convention (relative to each arm's control_interface node):
    #   ~/bi_teleoperation/self_pose         (PoseStamped)   — provided to peer follower
    #   ~/bi_teleoperation/self_velocity     (WrenchStamped) — provided to peer follower
    #   ~/bi_teleoperation/self_wrench       (WrenchStamped) — provided to peer leader
    #   ~/bi_teleoperation/self_stiffness    (WrenchStamped) — leader → follower
    #   ~/bi_teleoperation/self_damping      (WrenchStamped) — follower → leader
    #   ~/bi_teleoperation/upper_state_*     — published for upper-layer Python
    #
    # Python override channels (suggested, change as needed):
    #   /python_cmd/<arm>/stiffness  /python_cmd/<arm>/damping
    # ============================================================
    LEFT_LEADER_PREFIX = "/left_leader_arm/control_interface"
    RIGHT_LEADER_PREFIX = "/right_leader_arm/control_interface"
    LEFT_FOLLOWER_PREFIX = "/left_follower_arm/control_interface"
    RIGHT_FOLLOWER_PREFIX = "/right_arm/control_interface"

    def follower_block(peer_prefix, arm_tag):
        inbound = [
            {"name": "peer_pose",       "type": "pose",      "topic": f"{peer_prefix}/bi_teleoperation/self_pose"},
            {"name": "peer_velocity",   "type": "velocity",  "topic": f"{peer_prefix}/bi_teleoperation/self_velocity"},
            # {"name": "peer_stiffness",  "type": "stiffness", "topic": f"{peer_prefix}/bi_teleoperation/self_stiffness"},
            # # Optional Python override for K. Leave unsubscribed unless apply.stiffness is switched to this.
            # {"name": "python_stiffness","type": "stiffness", "topic": f"/python_cmd/{arm_tag}/stiffness"},
        ]
        outbound = [
            {"name": "self_pose",            "type": "pose",      "topic": "~/bi_teleoperation/self_pose",      "source": "actual_position"},
            {"name": "self_velocity",        "type": "velocity",  "topic": "~/bi_teleoperation/self_velocity",  "source": "actual_velocity"},
            {"name": "self_wrench",          "type": "wrench",   "topic": "~/bi_teleoperation/self_wrench",   "source": "actual_force"},
            {"name": "self_damping",         "type": "damping",  "topic": "~/bi_teleoperation/self_damping",  "source": "param_damping"},
            {"name": "upper_state_pose",     "type": "pose",     "topic": "~/bi_teleoperation/upper_state_pose",     "source": "actual_position"},
            {"name": "upper_state_velocity", "type": "velocity", "topic": "~/bi_teleoperation/upper_state_velocity", "source": "actual_velocity"},
            {"name": "upper_state_force",    "type": "wrench",   "topic": "~/bi_teleoperation/upper_state_force",    "source": "actual_force"},
            {"name": "upper_state_K",        "type": "stiffness","topic": "~/bi_teleoperation/upper_state_K",        "source": "param_stiffness"},
            {"name": "upper_state_D",        "type": "damping",  "topic": "~/bi_teleoperation/upper_state_D",        "source": "param_damping"},
        ]
        apply = {
            "pose":      "peer_pose",
            "velocity":  "peer_velocity",
            # 想让对端用 K_tele 控制本臂时，把 peer_stiffness（或 python_stiffness）
            # 在 inbound 里取消注释，并把下行打开：
            # "stiffness": "peer_stiffness",
            # leave wrench/damping unset (follower doesn't apply them)
        }
        return bi_tele_params("follower", inbound, outbound, apply)

    def leader_block(peer_prefix, arm_tag):
        inbound = [
            {"name": "peer_pose",       "type": "pose",      "topic": f"{peer_prefix}/bi_teleoperation/self_pose"},
            {"name": "peer_velocity",   "type": "velocity",  "topic": f"{peer_prefix}/bi_teleoperation/self_velocity"},
            # {"name": "peer_wrench",   "type": "wrench",  "topic": f"{peer_prefix}/bi_teleoperation/self_wrench"},
            # {"name": "peer_damping",  "type": "damping", "topic": f"{peer_prefix}/bi_teleoperation/self_damping"},
            # {"name": "python_damping","type": "damping", "topic": f"/python_cmd/{arm_tag}/damping"},
        ]
        outbound = [
            {"name": "self_pose",            "type": "pose",      "topic": "~/bi_teleoperation/self_pose",      "source": "actual_position"},
            {"name": "self_velocity",        "type": "velocity",  "topic": "~/bi_teleoperation/self_velocity",  "source": "actual_velocity"},
            {"name": "self_stiffness",       "type": "stiffness", "topic": "~/bi_teleoperation/self_stiffness", "source": "param_stiffness"},
            {"name": "upper_state_pose",     "type": "pose",      "topic": "~/bi_teleoperation/upper_state_pose",     "source": "actual_position"},
            {"name": "upper_state_velocity", "type": "velocity",  "topic": "~/bi_teleoperation/upper_state_velocity", "source": "actual_velocity"},
            {"name": "upper_state_force",    "type": "wrench",    "topic": "~/bi_teleoperation/upper_state_force",    "source": "actual_force"},
            {"name": "upper_state_K",        "type": "stiffness", "topic": "~/bi_teleoperation/upper_state_K",        "source": "param_stiffness"},
            {"name": "upper_state_D",        "type": "damping",   "topic": "~/bi_teleoperation/upper_state_D",        "source": "param_damping"},
        ]
        apply = {
            # 让 leader 也跟随 peer 的位置/速度（双边 position-position 互推）
            "pose":      "peer_pose",
            "velocity":  "peer_velocity",
            # 想让 follower 把力反馈/阻尼回灌到 leader 时，把 peer_wrench / peer_damping
            # 在 inbound 里取消注释，并把下面对应行打开：
            # "wrench":  "peer_wrench",
            # "damping": "peer_damping",
        }
        return bi_tele_params("leader", inbound, outbound, apply)

    key_publisher_terminal = ExecuteProcess(
        cmd=[
            'xterm', '-title', 'Key Publisher',
            '-geometry', '80x24+1000+100',
            '-e', 'ros2 run minder1_franka_interface key_publisher_node'
        ],
        output='screen',
        name='key_publisher_terminal'
    )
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
                # default_value="franka_gripper",
                default_value="None",
                description="End-effector type.",
            ),
            DeclareLaunchArgument(
                discount_factors_parameter_name,
                default_value="[0.15, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4]",
                description="Joint velocity discount factors.",
            ),
            DeclareLaunchArgument(
                use_wrench_sensor_parameter_name,
                default_value="false",
                description="True if wrench sensor is used.",
            ),

            # ====================== LEFT FOLLOWER ======================
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="left_follower_arm",
                parameters=[
                    left_follower_gripper_params,
                    follower_left_config_filepath,
                    variable_impedance_config_filepath,
                    biceps_curl_config_filepath,
                    {
                        robot_ip_parameter_name: "192.168.0.103",
                        arm_id_parameter_name: "left_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.113",
                        control_type_parameter_name: "impedance_control",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_urdf_parameter_name: robot_urdf_filepath_left,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],

                        "experiment_type": "bi_teleoperation",
                        variable_impedance_type_parameter_name: "tele_follower_constant",
                        "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
                        "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
                        "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
                        "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
                        "inertia_tcp": [1.0, 1.0, 1.0, 0.1, 0.1, 0.1],
                        "start_tcp_position": [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.3, 0.3, 1.0],
                        "end_tcp_position":   [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.3, 0.3, 1.0],
                        "Y_axis_bias": -0.0,
                        'record_folder': record_folder,
                        **follower_block(LEFT_LEADER_PREFIX, "left_follower"),
                    }
                ],
                output="screen",
            ),

            # ====================== RIGHT FOLLOWER ======================
            # Node(
            #     package="minder1_franka_interface",
            #     executable="minder1_franka_interface",
            #     namespace="right_arm",
            #     parameters=[
            #         right_follower_gripper_params,
            #         follower_right_config_filepath,
            #         variable_impedance_config_filepath,
            #         {
            #             robot_ip_parameter_name: "192.168.0.104",
            #             arm_id_parameter_name: "right_arm",
            #             use_wrench_sensor_parameter_name: use_wrench_sensor,
            #             wrench_sensor_ip_parameter_name: "192.168.0.114",
            #             control_type_parameter_name: "impedance_control",
            #             end_effector_type_parameter_name: end_effector_type,
            #             discount_factors_parameter_name: discount_factors,
            #             robot_description_parameter_name: robot_description,
            #             drake_description_urdf_parameter_name: robot_urdf_filepath_right,
            #             drake_description_parameter_name: drake_description,
            #             gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],
            #
            #             "experiment_type": "bi_teleoperation",
            #             variable_impedance_type_parameter_name: "tele_follower_constant",
            #             "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
            #             "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
            #             "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
            #             "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
            #             "inertia_tcp": [1.0, 1.0, 1.0, 0.1, 0.1, 0.1],
            #             "start_tcp_position": [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.3, 0.3, 1.0],
            #             "end_tcp_position":   [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.3, 0.3, 1.0],
            #             "Y_axis_bias": 0.0,
            #             'record_folder': record_folder,
            #             **follower_block(RIGHT_LEADER_PREFIX, "right_follower"),
            #         }
            #     ],
            #     output="screen",
            # ),

            # ====================== LEFT LEADER ======================
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="left_leader_arm",
                parameters=[
                    leader_left_config_filepath,
                    variable_impedance_config_filepath,
                    biceps_curl_config_filepath,
                    {
                        robot_ip_parameter_name: "192.168.0.101",
                        arm_id_parameter_name: "left_arm",
                        control_type_parameter_name: "impedance_control",
                        end_effector_type_parameter_name: 'None',
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_urdf_parameter_name: robot_urdf_filepath_left,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],

                        "experiment_type": "bi_teleoperation",
                        variable_impedance_type_parameter_name: "high_constant", # 单边遥操作轻一些 high_constant % 双边 tele_follower_constant
                        "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
                        "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
                        "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
                        "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
                        "inertia_tcp": [8.0, 8.0, 8.0, 0.5, 0.5, 0.5],
                        "start_tcp_position": [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.3, 0.3, 1.0],
                        "end_tcp_position":   [1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, 0.3, 0.3, 1.0],
                        "Y_axis_bias": 0.0,
                        'record_folder': record_folder,
                        **leader_block(LEFT_FOLLOWER_PREFIX, "left_leader"),
                    }
                ],
                output="screen",
            ),

            # ====================== RIGHT LEADER ======================
            # Node(
            #     package="minder1_franka_interface",
            #     executable="minder1_franka_interface",
            #     namespace="right_leader_arm",
            #     parameters=[
            #         leader_right_config_filepath,
            #         variable_impedance_config_filepath,
            #         biceps_curl_config_filepath,
            #         {
            #             robot_ip_parameter_name: "192.168.0.102",
            #             arm_id_parameter_name: "right_arm",
            #             control_type_parameter_name: "impedance_control",
            #             end_effector_type_parameter_name: 'None',
            #             discount_factors_parameter_name: discount_factors,
            #             robot_description_parameter_name: robot_description,
            #             drake_description_urdf_parameter_name: robot_urdf_filepath_right,
            #             drake_description_parameter_name: drake_description,
            #             gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],
            #
            #             "experiment_type": "bi_teleoperation",
            #             variable_impedance_type_parameter_name: "high_constant",
            #             "stiffness_joint": [40.0, 40.0, 40.0, 30.0, 20.0, 20.0, 20.0],
            #             "damping_joint": [4.0, 4.0, 4.0, 3.0, 2.0, 2.0, 2.0],
            #             "stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
            #             "damping_tcp": [20.0, 20.0, 20.0, 3.0, 3.0, 3.0],
            #             "inertia_tcp": [8.0, 8.0, 8.0, 0.5, 0.5, 0.5],
            #             "start_tcp_position": [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.3, 0.3, 1.0],
            #             "end_tcp_position":   [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 0.8, -0.3, 0.3, 1.0],
            #             "Y_axis_bias": -0.0,
            #             'record_folder': record_folder,
            #             **leader_block(RIGHT_FOLLOWER_PREFIX, "right_leader"),
            #         }
            #     ],
            #     output="screen",
            # ),

            # 注意：本 launch 不启动 minder1_msg_helper —— 每个臂的实验通过
            # BiTeleoperationIO 直接订阅对端 topic，frame_id 不再需要转发器重写。

            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),

            key_publisher_terminal,
            cleanup_on_shutdown,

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
                    'enable_main_window': enable_main_window,
                    'enable_position_error_display': enable_position_error_display,
                    'position_error_robots': ['right_leader_arm', 'left_leader_arm'],
                    'position_error_topic_suffix': 'position_error',
                    'position_error_max_range': 0.06,
                    'position_error_window_title': 'Dual Arm Position Error',
                    'enable_force_display': enable_force_display,
                    'force_display_robots': ['left_leader_arm', 'right_leader_arm'],
                    'force_display_topic_suffix': 'control_interface/tcp_wrench',
                    'force_display_max_force': 50.0,
                    'force_display_max_torque': 10.0,
                    'force_display_window_title': 'Dual Arm Force Monitor',
                    'window_layout': 'horizontal',
                    'window_spacing': 20,
                }],
            ),
        ]
    )
