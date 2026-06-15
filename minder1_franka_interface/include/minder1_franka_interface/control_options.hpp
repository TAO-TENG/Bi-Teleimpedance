// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#pragma once

#include <array>
#include <string>

#include "minder1_franka_interface/utils.hpp"

namespace minder1_franka_interface {

enum ControlTypes {
  JOINT_POSITIONS,
  JOINT_VELOCITIES,
  JOINT_TORQUES,
  CARTESIAN_POSE,
  CARTESIAN_VELOCITY,
  CARTESIAN_TORQUES,
  CARTESIAN_POSE_WITH_NSP_TORQUES,
  LEADER_ARM_CONTROL,
  IMPEDANCE_CONTROL,
};

class ControlTypeOptions {
public:
  ControlTypeOptions() = default;

  int getType(const std::string &type_str);
  void showValidTypes(const rclcpp::Logger &logger) const;

private:
  // These control types should have one-on-one correspondence with the enum
  // ControlType
  std::array<std::string, 9> control_types_ = {
      "joint_positions", "joint_velocities",   "joint_torques",
      "cartesian_pose",  "cartesian_velocity", "cartesian_torques",
      "cartesian_pose_with_nsp_torques", "leader_arm_control", "impedance_control"};
};
} // namespace minder1_franka_interface
