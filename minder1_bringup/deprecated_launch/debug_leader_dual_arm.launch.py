import os
import xacro
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_xacro_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "robots", "minder1_tilted_mounting.urdf.xacro"
    )
    # Define arguments to pass to xacro
    robot_xacro_args = {"ee_id": "franka_umi", "has_wrench_sensor": "true", "right_angle_adapter": "true"}
    robot_description = xacro.process_file(robot_xacro_filepath, mappings=robot_xacro_args).toprettyxml(indent="  ")

    # Robot description tailored for Drake
    drake_xacro_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "robots",
        "minder1_drake_tilted_mounting.urdf.xacro"
    )
    drake_xacro_args = {"ee_id": "franka_fixed", "has_wrench_sensor": "true", "right_angle_adapter": "true"}
    drake_description = xacro.process_file(drake_xacro_filepath, mappings=drake_xacro_args).toprettyxml(indent="  ")

    srdf_filepath = os.path.join(
        get_package_share_directory("minder1_description"), "config",
        "minder1_franka_hand_tilted_mounting.srdf"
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
    pose_frame_id_parameter_name = "pose_frame_id"

    # parameter for CartesianMotionPlanner
    motion_planner_pid_vel_parameter_name = "motion_planner_pid_vel"
    motion_planner_pid_acc_parameter_name = "motion_planner_pid_acc"

    # parameter for CartesianPoseWithNSPTorquesInterface
    nsp_type_parameter_name = "nsp_type"
    use_nsp_manipulation_optimization_parameter_name = "use_nsp_manipulation_optimization"
    use_nsp_static_position_optimization_parameter_name = "use_nsp_static_position_optimization"
    use_mass_matrix_parameter_name = "use_mass_matrix"
    cartesian_stiffness_parameter_name = "cartesian_stiffness"

    # External wrench sensor params
    use_wrench_sensor_parameter_name = "use_wrench_sensor"
    wrench_sensor_ip_parameter_name = "wrench_sensor_ip"

    # Admittance controller params
    use_admittance_controller_parameter_name = "use_admittance_controller"
    admittance_mass_parameter_name = "admittance_mass"
    admittance_damping_parameter_name = "admittance_damping"
    admittance_k_parameter_name = "admittance_k"

    # Configuration for ros2 loop rate
    ros2_loop_rate_parameter_name = "ros2_loop_rate"

    end_effector_type = LaunchConfiguration(end_effector_type_parameter_name)
    discount_factors = LaunchConfiguration(discount_factors_parameter_name)
    use_wrench_sensor = LaunchConfiguration(use_wrench_sensor_parameter_name)
    nsp_type = LaunchConfiguration(nsp_type_parameter_name)
    use_nsp_manipulation_optimization = LaunchConfiguration(use_nsp_manipulation_optimization_parameter_name)
    use_nsp_static_position_optimization = LaunchConfiguration(use_nsp_static_position_optimization_parameter_name)
    use_mass_matrix = LaunchConfiguration(use_mass_matrix_parameter_name)
    cartesian_stiffness = LaunchConfiguration(cartesian_stiffness_parameter_name)
    motion_planner_pid_vel = LaunchConfiguration(motion_planner_pid_vel_parameter_name)
    motion_planner_pid_acc = LaunchConfiguration(motion_planner_pid_acc_parameter_name)
    use_admittance_controller = LaunchConfiguration(use_admittance_controller_parameter_name)
    admittance_mass = LaunchConfiguration(admittance_mass_parameter_name)
    admittance_damping = LaunchConfiguration(admittance_damping_parameter_name)
    admittance_k = LaunchConfiguration(admittance_k_parameter_name)
    ros2_loop_rate = LaunchConfiguration(ros2_loop_rate_parameter_name)

    rviz_file = os.path.join(
        get_package_share_directory("minder1_description"),
        "rviz",
        "visualize_minder1.rviz",
    )

    high_freq_topics = [
        "/left_arm/control_interface/joint_states",
        "/right_arm/control_interface/joint_states",
    ]
    low_freq_topics = [
        "/left_arm/franka_gripper_interface/joint_states",
        "/right_arm/franka_gripper_interface/joint_states",
    ]

    right_gripper_params = os.path.join(
        get_package_share_directory("minder1_bringup"), "config", "right_gripper_params.yaml"
    )
    left_gripper_params = os.path.join(
        get_package_share_directory("minder1_bringup"), "config", "left_gripper_params.yaml"
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                end_effector_type_parameter_name,
                default_value="none",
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
                default_value="true",
                description="True if the wrench sensor is to be used. False when doing calibration.",
            ),
            DeclareLaunchArgument(
                nsp_type_parameter_name,
                default_value="dynamically_consistent",
                description="Null space mass matrix type used for calculate null space torque. Could be"
                            "dynamically_consistent or kinematic.",
            ),
            DeclareLaunchArgument(
                use_nsp_manipulation_optimization_parameter_name,
                default_value="false",
                description="True if the null space manipulation optimization torque is to be used.",
            ),
            DeclareLaunchArgument(
                use_nsp_static_position_optimization_parameter_name,
                default_value="true",
                description="True if the static joint position torque is to be used.",
            ),
            DeclareLaunchArgument(
                use_mass_matrix_parameter_name,
                default_value="true",
                description="True if the mass matrix represented in the end-effector space is to be used.",
            ),
            DeclareLaunchArgument(
                cartesian_stiffness_parameter_name,
                default_value="[140.0, 150.0]",
                description="An array with size of 2 indicating the translational and rotational stiffness respectively "
                            "in the cartesian space.",
            ),
            DeclareLaunchArgument(
                motion_planner_pid_vel_parameter_name,
                default_value="[20.0, 0.0, 10.0]",
                description="Kp, Kd and Ki for angular velocity pid controller.",
            ),
            DeclareLaunchArgument(
                motion_planner_pid_acc_parameter_name,
                default_value="[20.0, 0.0 ,0.0]",
                description="Kp, Kd and Ki for angular acceleration pid controller.",
            ),
            DeclareLaunchArgument(
                use_admittance_controller_parameter_name,
                default_value="true",
                description="True if the admittance controller is to be used to modify the output from the cartesian "
                            "motion planner",
            ),
            DeclareLaunchArgument(
                admittance_mass_parameter_name,
                default_value="[0.08, 0.08, 0.08, 0.0008, 0.0008, 0.0008]",
                description="An array indicating the inertia property of the virtual admittance system.",
            ),
            DeclareLaunchArgument(
                admittance_damping_parameter_name,
                default_value="[17.0, 17.0, 17.0, 1.0, 1.0, 1.0]",
                description="An array indicating the damping property of the virtual admittance system. Optimal value: "
                            "2sqrt(mk)",
            ),
            DeclareLaunchArgument(
                admittance_k_parameter_name,
                # default_value="[0.5, 0.5, 0.5, 0.01, 0.01, 0.01]",
                default_value="[5.0, 5.0, 5.0, 0.8, 0.8, 0.8]",
                description="An array indicating the stiffness property of the virtual admittance system.",
            ),
            DeclareLaunchArgument(
                ros2_loop_rate_parameter_name,
                default_value="200",
                description="An integer greater than 0 indicating the ros2 publication loop frequency.",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="right_arm",
                parameters=[
                    right_gripper_params,
                    {
                        robot_ip_parameter_name: "192.168.0.104",
                        arm_id_parameter_name: "right_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.112",
                        control_type_parameter_name: "cartesian_pose_with_nsp_torques",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["right_arm_finger_joint1", "right_arm_finger_joint2"],
                        pose_frame_id_parameter_name: "kEndEffector",
                        nsp_type_parameter_name: nsp_type,
                        use_nsp_manipulation_optimization_parameter_name: use_nsp_manipulation_optimization,
                        use_nsp_static_position_optimization_parameter_name: use_nsp_static_position_optimization,
                        use_mass_matrix_parameter_name: use_mass_matrix,
                        cartesian_stiffness_parameter_name: cartesian_stiffness,
                        motion_planner_pid_vel_parameter_name: motion_planner_pid_vel,
                        motion_planner_pid_acc_parameter_name: motion_planner_pid_acc,
                        use_admittance_controller_parameter_name: use_admittance_controller,
                        admittance_mass_parameter_name: admittance_mass,
                        admittance_damping_parameter_name: admittance_damping,
                        admittance_k_parameter_name: admittance_k,
                        ros2_loop_rate_parameter_name: ros2_loop_rate,
                    }
                ],
                output="screen",
            ),
            Node(
                package="minder1_franka_interface",
                executable="minder1_franka_interface",
                namespace="left_arm",
                parameters=[
                    left_gripper_params,
                    {
                        robot_ip_parameter_name: "192.168.0.103",
                        arm_id_parameter_name: "left_arm",
                        use_wrench_sensor_parameter_name: use_wrench_sensor,
                        wrench_sensor_ip_parameter_name: "192.168.0.111",
                        control_type_parameter_name: "cartesian_pose_with_nsp_torques",
                        end_effector_type_parameter_name: end_effector_type,
                        discount_factors_parameter_name: discount_factors,
                        robot_description_parameter_name: robot_description,
                        drake_description_parameter_name: drake_description,
                        gripper_joint_names_parameter_name: ["left_arm_finger_joint1", "left_arm_finger_joint2"],
                        pose_frame_id_parameter_name: "kEndEffector",
                        nsp_type_parameter_name: nsp_type,
                        use_nsp_manipulation_optimization_parameter_name: use_nsp_manipulation_optimization,
                        use_nsp_static_position_optimization_parameter_name: use_nsp_static_position_optimization,
                        use_mass_matrix_parameter_name: use_mass_matrix,
                        cartesian_stiffness_parameter_name: cartesian_stiffness,
                        motion_planner_pid_vel_parameter_name: motion_planner_pid_vel,
                        motion_planner_pid_acc_parameter_name: motion_planner_pid_acc,
                        use_admittance_controller_parameter_name: use_admittance_controller,
                        admittance_mass_parameter_name: admittance_mass,
                        admittance_damping_parameter_name: admittance_damping,
                        admittance_k_parameter_name: admittance_k,
                        ros2_loop_rate_parameter_name: ros2_loop_rate,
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
