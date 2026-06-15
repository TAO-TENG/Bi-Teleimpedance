// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <variant>

#include "minder1_franka_interface/control_interfaces.hpp"
#include "minder1_franka_interface/control_options.hpp"
#include "minder1_franka_interface/franka_gripper_interface.hpp"

using namespace minder1_franka_interface;
using EndEffectorInterfaceVariant =
    std::variant<std::shared_ptr<FrankaGripperInterface>>;
using ControlInterfaceVariant =
    std::variant<std::shared_ptr<JointPositionsInterface>,
                 std::shared_ptr<JointVelocitiesInterface>,
                 std::shared_ptr<JointTorquesInterface>,
                 std::shared_ptr<CartesianPoseInterface>,
                 std::shared_ptr<CartesianVelocityInterface>,
                 std::shared_ptr<CartesianPoseWithNSPTorquesInterface>,
                 std::shared_ptr<LeaderArmControlInterface>,
                 std::shared_ptr<ImpedanceInterface>>;

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto nh = rclcpp::Node::make_shared("minder1_franka_interface");
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node(nh);

  std::string control_type = nh->declare_parameter("control_type", "?");
  RCLCPP_INFO(nh->get_logger(), "control_type set as: %s",
              control_type.c_str());

  std::string ee_type = nh->declare_parameter("end_effector_type", "?");
  RCLCPP_INFO(nh->get_logger(), "end_effector_type set as: %s",
              ee_type.c_str());

  EndEffectorInterfaceVariant ee_interface;

  if (ee_type == "franka_gripper") {
    ee_interface = std::make_shared<FrankaGripperInterface>();
    executor.add_node(
        std::get<std::shared_ptr<FrankaGripperInterface>>(ee_interface));
  } else {
    RCLCPP_INFO(nh->get_logger(), "No end-effector is used");
  }

  std::thread arm_control_thread;
  std::thread arm_publish_joint_states_thread;
  std::thread arm_publish_external_wrench_thread;

  ControlInterfaceVariant variant_control_interface;

  ControlTypeOptions type_options;
  switch (type_options.getType(control_type)) {
  case JOINT_POSITIONS: {
    variant_control_interface = std::make_shared<JointPositionsInterface>();
    auto control_interface = std::get<std::shared_ptr<JointPositionsInterface>>(
        variant_control_interface);
    control_interface->initializeGenerator();

    arm_control_thread =
        std::thread(&JointPositionsInterface::control, control_interface);
    arm_publish_joint_states_thread = std::thread(
        &JointPositionsInterface::publishJointStates, control_interface);
    arm_publish_external_wrench_thread = std::thread(
        &JointPositionsInterface::publishExternalWrench, control_interface);
    executor.add_node(control_interface);
    break;
  }
  case JOINT_VELOCITIES: {
    variant_control_interface = std::make_shared<JointVelocitiesInterface>();
    auto control_interface =
        std::get<std::shared_ptr<JointVelocitiesInterface>>(
            variant_control_interface);
    control_interface->initializeGenerator();
    arm_control_thread =
        std::thread(&JointVelocitiesInterface::control, control_interface);
    arm_publish_joint_states_thread = std::thread(
        &JointVelocitiesInterface::publishJointStates, control_interface);
    arm_publish_external_wrench_thread = std::thread(
      &JointVelocitiesInterface::publishExternalWrench, control_interface);
    executor.add_node(control_interface);
    break;
  }
  case JOINT_TORQUES: {
    variant_control_interface = std::make_shared<JointTorquesInterface>();
    auto control_interface = std::get<std::shared_ptr<JointTorquesInterface>>(
        variant_control_interface);
    control_interface->initializeGenerator();
    arm_control_thread =
        std::thread(&JointTorquesInterface::control, control_interface);
    arm_publish_joint_states_thread = std::thread(
        &JointTorquesInterface::publishJointStates, control_interface);
    executor.add_node(control_interface);
    break;
  }
  case CARTESIAN_POSE: {
    variant_control_interface = std::make_shared<CartesianPoseInterface>();
    auto control_interface = std::get<std::shared_ptr<CartesianPoseInterface>>(
        variant_control_interface);
    arm_control_thread =
        std::thread(&CartesianPoseInterface::control, control_interface);
    executor.add_node(control_interface);
    //   arm_control_thread = std::thread(
    //       &JointImpedanceTorquesInterface::control, frankx_interface);
    //   arm_subscribe_thread = std::thread(
    //       &JointImpedanceTorquesInterface::subscribe, frankx_interface);
    //   arm_publish_thread = std::thread(
    //       &JointImpedanceTorquesInterface::publish, frankx_interface);
    break;
  }
  case CARTESIAN_VELOCITY: {
    variant_control_interface = std::make_shared<CartesianVelocityInterface>();
    //   arm_control_thread = std::thread(
    //       &JointImpedanceTorquesInterface::control, frankx_interface);
    //   arm_subscribe_thread = std::thread(
    //       &JointImpedanceTorquesInterface::subscribe, frankx_interface);
    //   arm_publish_thread = std::thread(
    //       &JointImpedanceTorquesInterface::publish, frankx_interface);
    break;
  }
  case CARTESIAN_TORQUES: {
    //   auto frankx_interface =
    //       std::make_shared<CartesianImpedanceTorquesInterface>(nh);
    //   arm_control_thread = std::thread(
    //       &CartesianImpedanceTorquesInterface::control, frankx_interface);
    //   arm_subscribe_thread = std::thread(
    //       &CartesianImpedanceTorquesInterface::subscribe, frankx_interface);
    //   arm_publish_thread = std::thread(
    //       &CartesianImpedanceTorquesInterface::publish, frankx_interface);
    break;
  }
  case CARTESIAN_POSE_WITH_NSP_TORQUES: {
    variant_control_interface = std::make_shared<CartesianPoseWithNSPTorquesInterface>();
    auto control_interface = std::get<std::shared_ptr<CartesianPoseWithNSPTorquesInterface>>(
      variant_control_interface);
    control_interface->initializeGenerator();
    arm_control_thread =
      std::thread(&CartesianPoseWithNSPTorquesInterface::control, control_interface);
    arm_publish_joint_states_thread = std::thread(
      &CartesianPoseWithNSPTorquesInterface::publishJointStates, control_interface);
    arm_publish_external_wrench_thread = std::thread(
      &CartesianPoseWithNSPTorquesInterface::publishExternalWrench, control_interface);
    executor.add_node(control_interface);
    break;
    }
  case LEADER_ARM_CONTROL: {
      variant_control_interface = std::make_shared<LeaderArmControlInterface>();
      auto control_interface = std::get<std::shared_ptr<LeaderArmControlInterface>>(
          variant_control_interface);
      control_interface->initializeGenerator();
      arm_control_thread =
          std::thread(&LeaderArmControlInterface::control, control_interface);
      arm_publish_joint_states_thread = std::thread(
          &LeaderArmControlInterface::publishJointStates, control_interface);
      executor.add_node(control_interface);
      break;
  }
  case IMPEDANCE_CONTROL: {
    variant_control_interface = std::make_shared<ImpedanceInterface>();
    auto control_interface = std::get<std::shared_ptr<ImpedanceInterface>>(
        variant_control_interface);
    control_interface->initializeGenerator();
    arm_control_thread =
        std::thread(&ImpedanceInterface::control, control_interface);
    arm_publish_joint_states_thread = std::thread(
        &ImpedanceInterface::publishJointStates, control_interface);
    executor.add_node(control_interface);
    break;
  }
  default: {
    RCLCPP_WARN(nh->get_logger(), "Control type %s is not supported",
                control_type.c_str());
    type_options.showValidTypes(nh->get_logger());
  }
  }
  executor.spin();

  arm_control_thread.join();
  // arm_publish_joint_states_thread.join();
  // arm_publish_external_wrench_thread.join();

  rclcpp::shutdown();
  return 0;
}
