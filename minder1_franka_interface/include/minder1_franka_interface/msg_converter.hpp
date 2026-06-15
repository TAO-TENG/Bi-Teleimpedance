// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace minder1_franka_interface {

class MsgConverter final : public rclcpp::Node {

  using JointState = sensor_msgs::msg::JointState;
  using WrenchStamped = geometry_msgs::msg::WrenchStamped;
  using TransformStamped = geometry_msgs::msg::TransformStamped;
  using PoseStamped = geometry_msgs::msg::PoseStamped;

public:
  MsgConverter();
  ~MsgConverter() override = default;

private:
  std::vector<std::string> source_joint_state_topics_;
  std::vector<std::string> target_joint_state_topics_;

  std::vector<std::string> source_wrench_topics_;
  std::vector<std::string> target_wrench_topics_;

  std::vector<std::string> source_wrench_sensor_topics_;
  std::vector<std::string> target_wrench_sensor_topics_;

  std::vector<std::string> source_transform_stamped_topics_;
  std::vector<std::string> target_transform_stamped_topics_;

  std::vector<std::string> source_cartesian_pose_topics_;
  std::vector<std::string> target_cartesian_pose_topics_;

  std::vector<rclcpp::Subscription<JointState>::SharedPtr>
      source_joint_state_subscribers_;

  std::vector<rclcpp::Publisher<JointState>::SharedPtr>
      target_joint_state_publishers_;

  std::vector<rclcpp::Subscription<WrenchStamped>::SharedPtr>
      source_wrench_subscribers_;

  std::vector<rclcpp::Publisher<WrenchStamped>::SharedPtr>
      target_wrench_publishers_;

  std::vector<rclcpp::Subscription<WrenchStamped>::SharedPtr>
      source_wrench_sensor_subscribers_;

  std::vector<rclcpp::Publisher<WrenchStamped>::SharedPtr>
      target_wrench_sensor_publishers_;

std::vector<rclcpp::Subscription<TransformStamped>::SharedPtr>
      source_transform_stamped_subscribers_;

  std::vector<rclcpp::Publisher<TransformStamped>::SharedPtr>
      target_transform_stamped_publishers_;

  std::vector<rclcpp::Subscription<PoseStamped>::SharedPtr>
      source_cartesian_pose_subscribers_;

  std::vector<rclcpp::Publisher<PoseStamped>::SharedPtr>
      target_cartesian_pose_publishers_;

  bool use_wrench_sensor_;

  void jointStatesCb(const JointState &msg, const size_t &index) const;

  void wrenchCb(const WrenchStamped &msg, const size_t &index) const;

  void wrenchSensorCb(const WrenchStamped &msg, const size_t &index) const;

  void transformStampedCb(const TransformStamped &msg,
                          const size_t &index) const;

  void cartesianPoseCb(const PoseStamped &msg,
                       const size_t &index) const;
};

} // namespace minder1_franka_interface
