// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include "minder1_franka_interface/msg_aggregator.hpp"

namespace minder1_franka_interface {

using namespace std::placeholders;

MsgAggregator::MsgAggregator() : Node("msg_aggregator") {
  this->declare_parameter("high_freq_topics", std::vector<std::string>{});
  this->get_parameter("high_freq_topics", high_freq_topics_);
  RCLCPP_INFO(this->get_logger(), "High frequency topics to aggregate:");
  logArrayLike(this->get_logger(), high_freq_topics_);

  this->declare_parameter<int>("high_freq_topic_size");
  if (!this->get_parameter("high_freq_topic_size", high_freq_topic_size_)) {
    RCLCPP_FATAL(this->get_logger(), "Parameter 'high_freq_topic_size' must be set! Exiting.");
    rclcpp::shutdown();
    return;
  }
  RCLCPP_INFO(this->get_logger(), "High frequency topic size: %d", high_freq_topic_size_);

  this->declare_parameter<int>("low_freq_topic_size");
  if (!this->get_parameter("low_freq_topic_size", low_freq_topic_size_)) {
    RCLCPP_FATAL(this->get_logger(), "Parameter 'low_freq_topic_size' must be set! Exiting.");
    rclcpp::shutdown();
    return;
  }
  RCLCPP_INFO(this->get_logger(), "Low frequency topic size: %d", low_freq_topic_size_);

  this->declare_parameter("low_freq_topics", std::vector<std::string>{});
  this->get_parameter("low_freq_topics", low_freq_topics_);
  RCLCPP_INFO(this->get_logger(), "Low frequency topics to aggregate:");
  logArrayLike(this->get_logger(), low_freq_topics_);

  js_publisher_ = this->create_publisher<JointState>("/joint_states", 10);

  for (const auto &topic_name : high_freq_topics_) {
    auto subscriber = std::make_shared<MsgSubscriber>(this, topic_name);
    high_freq_subscribers_.push_back(subscriber);
  }

  for (const auto &topic_name : low_freq_topics_) {
    auto subscriber = std::make_shared<MsgSubscriber>(this, topic_name);
    low_freq_subscribers_.push_back(subscriber);
  }

  // TODO eliminate this limit
  if (high_freq_subscribers_.size() != high_freq_topics_.size()) {
    throw std::invalid_argument("high_freq_subscribers_ size is not euqal to " +
                                high_freq_topics_.size());
  }

  if (low_freq_subscribers_.size() != low_freq_topics_.size()) {
    throw std::invalid_argument("low_freq_subscribers_ size is not equal to " +
                                low_freq_topic_size_);
  }

  if (high_freq_topic_size_ == 2 && low_freq_topic_size_ == 2) {
    duo_high_frequency_synchronizer_ = std::make_shared<DuoPolicySynchronizer>(
      DuoPolicy(10), *high_freq_subscribers_[0], *high_freq_subscribers_[1]);

    duo_high_frequency_synchronizer_->registerCallback(
        std::bind(&MsgAggregator::highFrequencyCB, this, _1, _2)); // NOLINT

    duo_low_frequency_synchronizer_ = std::make_shared<DuoPolicySynchronizer>(
        DuoPolicy(10), *low_freq_subscribers_[0], *low_freq_subscribers_[1]);

    duo_low_frequency_synchronizer_->registerCallback(
        std::bind(&MsgAggregator::lowFrequencyCB, this, _1, _2)); // NOLINT
  }
  else if (high_freq_topic_size_ == 1 && low_freq_topic_size_ == 1) {
    high_freq_subscribers_[0]->registerCallback(
      std::bind(&MsgAggregator::singleArmHighFeqMsgCB, this,_1));
    low_freq_subscribers_[0]->registerCallback(
      std::bind(&MsgAggregator::singleArmLowFeqMsgCB, this,_1));
  }
  else {
    RCLCPP_ERROR_ONCE(this->get_logger(),
                  "High frequency topic and low frequency topic do not have the same size or their size are over 2.");
    return;
  }

  RCLCPP_INFO(this->get_logger(), "⚓ Msg Aggregator initialized");
}
void MsgAggregator::highFrequencyCB(const JointState::ConstSharedPtr &msg_1,
                                    const JointState::ConstSharedPtr &msg_2) {
  JointState joint_state;
  joint_state.header.stamp = this->get_clock()->now();

  if (!aggregateJointState(msg_1, msg_2, joint_state)) {
    RCLCPP_ERROR_ONCE(this->get_logger(),
                      "High frequency name dim does not match position dim");
    return;
  }

  if (!low_freq_joint_states_.name.empty()) {
    for (size_t i = 0;  i < low_freq_joint_states_.name.size(); i++) {
      joint_state.name.push_back(low_freq_joint_states_.name[i]);
      joint_state.position.push_back(low_freq_joint_states_.position[i]);
      joint_state.velocity.push_back(low_freq_joint_states_.velocity[i]);
      joint_state.effort.push_back(low_freq_joint_states_.effort[i]);
    }
  }

  js_publisher_->publish(joint_state);
}

void MsgAggregator::lowFrequencyCB(const JointState::ConstSharedPtr &msg_1,
                                   const JointState::ConstSharedPtr &msg_2) {
  if (!aggregateJointState(msg_1, msg_2, low_freq_joint_states_)) {
    RCLCPP_ERROR_ONCE(this->get_logger(),
                      "Low frequency name dim does not match position dim");
  }
}

bool MsgAggregator::aggregateJointState(const JointState::ConstSharedPtr &msg_1,
                                        const JointState::ConstSharedPtr &msg_2,
                                        JointState &aggregated) {

  const size_t name_dim = msg_1->name.size() + msg_2->name.size();
  const size_t position_dim = msg_1->position.size() + msg_2->position.size();

  if (name_dim != position_dim) {
    return false;
  }

  aggregated.name.resize(name_dim);
  aggregated.position.resize(name_dim);
  aggregated.velocity.resize(name_dim);
  aggregated.effort.resize(name_dim);

  auto msg_temp = std::vector({msg_1, msg_2});

  size_t previous_dim = 0;
  for (const auto &msg : msg_temp) {
    std::copy(msg->name.begin(), msg->name.end(),
              aggregated.name.begin() + previous_dim);
    std::copy(msg->position.begin(), msg->position.end(),
              aggregated.position.begin() + previous_dim);
    if (msg->velocity.size() == msg->position.size()) {
      std::copy(msg->velocity.begin(), msg->velocity.end(),
                aggregated.velocity.begin() + previous_dim);
    }
    if (msg->effort.size() == msg->position.size()) {
      std::copy(msg->effort.begin(), msg->effort.end(),
                aggregated.effort.begin() + previous_dim);
    }
    previous_dim += msg->position.size();
  }

  return true;
}

  void MsgAggregator::singleArmHighFeqMsgCB(const JointState::ConstSharedPtr &msg){
  if (high_freq_topic_size_!=1 || low_freq_topic_size_!=1) {
    RCLCPP_ERROR_ONCE(this->get_logger(),
                  "High/Low frequency topic size is not 1");
    return;
  }
  JointState joint_state;
  joint_state.header.stamp = this->get_clock()->now();
  joint_state.name = msg->name;
  joint_state.position = msg->position;

  if (msg->velocity.size() == msg->position.size()) {
    joint_state.velocity = msg->velocity;
  }
  if (msg->effort.size() == msg->position.size()) {
    joint_state.effort = msg->effort;
  }

  if (!low_freq_joint_states_.name.empty()) {
    for (size_t i = 0;  i < low_freq_joint_states_.name.size(); i++) {
      joint_state.name.push_back(low_freq_joint_states_.name[i]);
      joint_state.position.push_back(low_freq_joint_states_.position[i]);
      joint_state.velocity.push_back(low_freq_joint_states_.velocity[i]);
      joint_state.effort.push_back(low_freq_joint_states_.effort[i]);
    }
  }

  js_publisher_->publish(joint_state);
}

  void MsgAggregator::singleArmLowFeqMsgCB(const JointState::ConstSharedPtr &msg){
  if (high_freq_topic_size_!=1 || low_freq_topic_size_!=1) {
    RCLCPP_ERROR_ONCE(this->get_logger(),
                  "High/Low frequency topic size is not 1");
    return;
  }
  low_freq_joint_states_.name = msg->name;
  low_freq_joint_states_.position = msg->position;

  if (msg->velocity.size() == msg->position.size()) {
    low_freq_joint_states_.velocity = msg->velocity;
  }
  if (msg->effort.size() == msg->position.size()) {
    low_freq_joint_states_.effort = msg->effort;
  }
}
} // namespace minder1_franka_interface