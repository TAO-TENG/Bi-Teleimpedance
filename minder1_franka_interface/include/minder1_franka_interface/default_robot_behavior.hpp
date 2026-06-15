// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#pragma once

#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_joint_stiffness.hpp>

namespace minder1_franka_interface {

inline franka_msgs::srv::SetJointStiffness::Request::SharedPtr
getDefaultJointStiffnessRequest() {
  auto request =
      std::make_shared<franka_msgs::srv::SetJointStiffness::Request>();
  // Default is 3000 N/rad:
  // https://frankaemika.github.io/docs/libfranka.html#:~:text=robot.setJointImpedance
  // Set to a low value to prevent vibration during leader-follower operation
  request->joint_stiffness.fill(1000.0);
  return request;
}

inline franka_msgs::srv::SetJointStiffness::Request::SharedPtr
getHighJointStiffnessRequest() {
  auto request =
      std::make_shared<franka_msgs::srv::SetJointStiffness::Request>();
  // Default is 3000 N/rad:
  request->joint_stiffness.fill(2000.0);
  return request;
}

inline franka_msgs::srv::SetJointStiffness::Request::SharedPtr
getLowJointStiffnessRequest() {
  auto request =
      std::make_shared<franka_msgs::srv::SetJointStiffness::Request>();
  // Default is 3000 N/rad:
  request->joint_stiffness.fill(500.0);
  return request;
}

inline franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr
getDefaultCollisionBehaviorRequest() {
  auto request =
      std::make_shared<franka_msgs::srv::SetFullCollisionBehavior::Request>();

  // Contact torque thresholds for each joint in Nm.
  request->lower_torque_thresholds_nominal = {
      25.0, 25.0, 22.0, 20.0,
      19.0, 17.0, 14.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  // Collision torque thresholds for each joint in Nm.
  // original * 4
  request->upper_torque_thresholds_nominal = {
      140.0, 140.0, 128.0, 120.0,
      116.0, 108.0, 96.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  request->lower_torque_thresholds_acceleration = {
      25.0, 25.0, 22.0, 20.0,
      19.0, 17.0, 14.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  // original * 4
  request->upper_torque_thresholds_acceleration = {
      140.0, 140.0, 128.0, 120.0,
      116.0, 108.0, 96.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  // Contact force thresholds for (x,y,z,R,P,Y) in N.
  request->lower_force_thresholds_nominal = {
      30.0, 30.0, 30.0,
      25.0, 25.0, 25.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  // original * 4
  request->upper_force_thresholds_nominal = {
      160.0, 160.0, 160.0,
      140.0, 140.0, 140.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  request->lower_force_thresholds_acceleration = {
      30.0, 30.0, 30.0,
      25.0, 25.0, 25.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  // original * 4
  request->upper_force_thresholds_acceleration = {
      160.0, 160.0, 160.0,
      140.0, 140.0, 140.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

  return request;
}
} // namespace minder1_franka_interface