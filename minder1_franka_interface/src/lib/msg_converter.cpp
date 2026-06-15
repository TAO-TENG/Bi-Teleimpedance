// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include "minder1_franka_interface/msg_converter.hpp"

#include <minder1_franka_interface/utils.hpp>

namespace minder1_franka_interface {

using namespace std::placeholders;

MsgConverter::MsgConverter() : Node("msg_converter") {
  this->declare_parameter("source_joint_state_topics",
                          std::vector<std::string>{});
  this->get_parameter("source_joint_state_topics", source_joint_state_topics_);

  this->declare_parameter("target_joint_state_topics",
                          std::vector<std::string>{});
  this->get_parameter("target_joint_state_topics", target_joint_state_topics_);
  assert(source_joint_state_topics_.size() ==
         target_joint_state_topics_.size());

  if (source_joint_state_topics_.empty()) {
    RCLCPP_INFO(this->get_logger(), "No joint state topics defined");
  } else {
    RCLCPP_INFO(this->get_logger(), "Source joint state topics:");
    logArrayLike(this->get_logger(), source_joint_state_topics_);
    RCLCPP_INFO(this->get_logger(), "Target joint state topics:");
    logArrayLike(this->get_logger(), target_joint_state_topics_);
  }

  this->declare_parameter("use_wrench_sensor", false);
  if (!this->has_parameter("use_wrench_sensor")) {
    throw std::runtime_error("Parameter 'use_wrench_sensor' is not set!");
  }
  this->get_parameter("use_wrench_sensor", use_wrench_sensor_);

  this->declare_parameter("source_wrench_topics", std::vector<std::string>{});
  this->get_parameter("source_wrench_topics", source_wrench_topics_);

  this->declare_parameter("target_wrench_topics", std::vector<std::string>{});
  this->get_parameter("target_wrench_topics", target_wrench_topics_);
  assert(source_wrench_topics_.size() == target_wrench_topics_.size());

  if (source_wrench_topics_.empty()) {
    RCLCPP_INFO(this->get_logger(), "No wrench topics defined");
  } else {
    RCLCPP_INFO(this->get_logger(), "Source wrench topics:");
    logArrayLike(this->get_logger(), source_wrench_topics_);
    RCLCPP_INFO(this->get_logger(), "Target wrench topics:");
    logArrayLike(this->get_logger(), target_wrench_topics_);
  }

  this->declare_parameter("source_wrench_sensor_topics", std::vector<std::string>{});
  this->get_parameter("source_wrench_sensor_topics", source_wrench_sensor_topics_);

  this->declare_parameter("target_wrench_sensor_topics", std::vector<std::string>{});
  this->get_parameter("target_wrench_sensor_topics", target_wrench_sensor_topics_);
  assert(source_wrench_sensor_topics_.size() == target_wrench_sensor_topics_.size());

  if (source_wrench_sensor_topics_.empty()) {
    RCLCPP_INFO(this->get_logger(), "No wrench sensor topics defined");
  } else {
    RCLCPP_INFO(this->get_logger(), "Source wrench sensor topics:");
    logArrayLike(this->get_logger(), source_wrench_sensor_topics_);
    RCLCPP_INFO(this->get_logger(), "Target wrench sensor topics:");
    logArrayLike(this->get_logger(), target_wrench_sensor_topics_);
  }

  assert((use_wrench_sensor_ && !source_wrench_sensor_topics_.empty()) ||
    (!use_wrench_sensor_ && !source_wrench_topics_.empty()));

  this->declare_parameter("source_transform_stamped_topics",
                          std::vector<std::string>{});
  this->get_parameter("source_transform_stamped_topics",
                      source_transform_stamped_topics_);

  this->declare_parameter("target_transform_stamped_topics",
                          std::vector<std::string>{});
  this->get_parameter("target_transform_stamped_topics",
                      target_transform_stamped_topics_);
  assert(source_transform_stamped_topics_.size() ==
         target_transform_stamped_topics_.size());

  if (source_transform_stamped_topics_.empty()) {
    RCLCPP_INFO(this->get_logger(), "No transform stamped topics defined");
  } else {
    RCLCPP_INFO(this->get_logger(), "Source transform stamped topics:");
    logArrayLike(this->get_logger(), source_transform_stamped_topics_);
    RCLCPP_INFO(this->get_logger(), "Target transform stamped topics:");
    logArrayLike(this->get_logger(), target_transform_stamped_topics_);
  }


  this->declare_parameter("source_cartesian_pose_topics",
                        std::vector<std::string>{});
  this->get_parameter("source_cartesian_pose_topics", source_cartesian_pose_topics_);

  this->declare_parameter("target_cartesian_pose_topics",
                          std::vector<std::string>{});
  this->get_parameter("target_cartesian_pose_topics", target_cartesian_pose_topics_);
  assert(source_cartesian_pose_topics_.size() ==
         target_cartesian_pose_topics_.size());

  if (source_cartesian_pose_topics_.empty()) {
    RCLCPP_INFO(this->get_logger(), "No cartesian pose topics defined");
  } else {
    RCLCPP_INFO(this->get_logger(), "Source cartesian pose topics:");
    logArrayLike(this->get_logger(), source_cartesian_pose_topics_);
    RCLCPP_INFO(this->get_logger(), "Target cartesian pose topics:");
    logArrayLike(this->get_logger(), target_cartesian_pose_topics_);
  }

  for (size_t i = 0; i < source_joint_state_topics_.size(); i++) {
    auto subscriber = this->create_subscription<JointState>(
        source_joint_state_topics_[i], 10,
        [this, i](const JointState &msg) { jointStatesCb(msg, i); });
    source_joint_state_subscribers_.push_back(subscriber);

    auto publisher =
        this->create_publisher<JointState>(target_joint_state_topics_[i], 10);
    target_joint_state_publishers_.push_back(publisher);
  }

  if (!use_wrench_sensor_) {
    for (size_t i = 0; i < source_wrench_topics_.size(); i++) {
      auto subscriber = this->create_subscription<WrenchStamped>(
          source_wrench_topics_[i], 10,
          [this, i](const WrenchStamped &msg) { wrenchCb(msg, i); });
      source_wrench_subscribers_.push_back(subscriber);

      auto publisher =
          this->create_publisher<WrenchStamped>(target_wrench_topics_[i], 10);
      target_wrench_publishers_.push_back(publisher);
    }
  }
  else {
    for (size_t i = 0; i < source_wrench_sensor_topics_.size(); i++) {
      auto subscriber = this->create_subscription<WrenchStamped>(
          source_wrench_sensor_topics_[i], 10,
          [this, i](const WrenchStamped &msg) { wrenchSensorCb(msg, i); });
      source_wrench_sensor_subscribers_.push_back(subscriber);

      auto publisher =
          this->create_publisher<WrenchStamped>(target_wrench_sensor_topics_[i], 10);
      target_wrench_sensor_publishers_.push_back(publisher);
    }
  }


  for (size_t i = 0; i < source_transform_stamped_topics_.size(); i++) {
    auto subscriber = this->create_subscription<TransformStamped>(
        source_transform_stamped_topics_[i], 10,
        [this, i](const TransformStamped &msg) { transformStampedCb(msg, i); });
    source_transform_stamped_subscribers_.push_back(subscriber);

    auto publisher = this->create_publisher<TransformStamped>(
        target_transform_stamped_topics_[i], 10);
    target_transform_stamped_publishers_.push_back(publisher);
  }

  for (size_t i = 0; i < source_cartesian_pose_topics_.size(); i++) {
    auto subscriber = this->create_subscription<PoseStamped>(
        source_cartesian_pose_topics_[i], 10,
        [this, i](const PoseStamped &msg) { cartesianPoseCb(msg, i); });
    source_cartesian_pose_subscribers_.push_back(subscriber);

    auto publisher = this->create_publisher<PoseStamped>(
        target_cartesian_pose_topics_[i], 10);
    target_cartesian_pose_publishers_.push_back(publisher);
  }
  RCLCPP_INFO(this->get_logger(), "⚓ Msg Converter initialized");
}

void MsgConverter::jointStatesCb(const JointState &msg,
                                 const size_t &index) const {
  JointState msg_out;
  msg_out.header.stamp = msg.header.stamp;
  msg_out.position = msg.position;
  msg_out.velocity = msg.velocity;
  msg_out.effort = msg.effort;
  target_joint_state_publishers_[index]->publish(msg_out);
}

void MsgConverter::wrenchCb(const WrenchStamped &msg,
                            const size_t &index) const {
  WrenchStamped msg_out = msg;
  // TODO make this configurable
  if (msg.header.frame_id == "left_arm_hand_tcp") {
    msg_out.header.frame_id = "left_leader_arm_hand_tcp";
  } else if (msg.header.frame_id == "right_arm_hand_tcp") {
    msg_out.header.frame_id = "right_leader_arm_hand_tcp";
  } else if (msg.header.frame_id == "left_arm_link8") {
    msg_out.header.frame_id = "left_leader_arm_link8";
  } else if (msg.header.frame_id == "right_arm_link8") {
    msg_out.header.frame_id = "right_leader_arm_link8";
  } else if (msg.header.frame_id == "tcp") {
    msg_out.header.frame_id = "tcp";
  } else {
    RCLCPP_ERROR(this->get_logger(), "Wrong frame id %s",
                 msg.header.frame_id.c_str());
    return;
  }
//  RCLCPP_INFO_STREAM(this->get_logger(), msg.header.frame_id);
  target_wrench_publishers_[index]->publish(msg_out);
}

void MsgConverter::wrenchSensorCb(const WrenchStamped &msg,
                                  const size_t &index) const {
  WrenchStamped msg_out = msg;
  if (msg.header.frame_id == "left_arm_hand_tcp") {
    msg_out.header.frame_id = "left_leader_arm_hand_tcp";
  } else if (msg.header.frame_id == "right_arm_hand_tcp") {
    msg_out.header.frame_id = "right_leader_arm_hand_tcp";
  } else if (msg.header.frame_id == "left_arm_link8") {
    msg_out.header.frame_id = "left_leader_arm_link8";
  } else if (msg.header.frame_id == "right_arm_link8") {
    msg_out.header.frame_id = "right_leader_arm_link8";
  } else if (msg.header.frame_id == "tcp") {
    msg_out.header.frame_id = "tcp";
  } else {
    RCLCPP_ERROR(this->get_logger(), "Wrong frame id %s",
                 msg.header.frame_id.c_str());
    return;
  }
  //  RCLCPP_INFO_STREAM(this->get_logger(), msg.header.frame_id);
  target_wrench_sensor_publishers_[index]->publish(msg_out);
}

void MsgConverter::transformStampedCb(const TransformStamped &msg,
                                      const size_t &index) const {
  TransformStamped msg_out = msg;
  msg_out.header.stamp = this->now();
  target_transform_stamped_publishers_[index]->publish(msg_out);
}

void MsgConverter::cartesianPoseCb(const PoseStamped &msg,
                                   const size_t &index) const {
  PoseStamped msg_out = msg;
  msg_out.header.stamp = this->now();
  target_cartesian_pose_publishers_[index]->publish(msg_out);
}

} // namespace minder1_franka_interface