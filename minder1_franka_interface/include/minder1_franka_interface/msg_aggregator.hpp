// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/time_synchronizer.h>
#include <sensor_msgs/msg/joint_state.hpp>

#include "minder1_franka_interface/utils.hpp"

namespace minder1_franka_interface {

class MsgAggregator final : public rclcpp::Node {

  using JointState = sensor_msgs::msg::JointState;
  using MsgSubscriber = message_filters::Subscriber<JointState>;
  using DuoPolicy =
      message_filters::sync_policies::ApproximateTime<JointState, JointState>;
  using DuoPolicySynchronizer = message_filters::Synchronizer<DuoPolicy>;

public:
  MsgAggregator();
  ~MsgAggregator() override = default;

private:
  // We consider high frequency to be >= 30Hz, while low frequency to be < 30Hz
  std::vector<std::string> high_freq_topics_;
  std::vector<std::string> low_freq_topics_;
  int high_freq_topic_size_;
  int low_freq_topic_size_;

  std::vector<std::shared_ptr<MsgSubscriber>> high_freq_subscribers_;
  std::vector<std::shared_ptr<MsgSubscriber>> low_freq_subscribers_;

  std::shared_ptr<DuoPolicySynchronizer> duo_high_frequency_synchronizer_;
  std::shared_ptr<DuoPolicySynchronizer> duo_low_frequency_synchronizer_;

  JointState low_freq_joint_states_;

  rclcpp::Publisher<JointState>::SharedPtr js_publisher_;

  void highFrequencyCB(const JointState::ConstSharedPtr &msg_1,
                       const JointState::ConstSharedPtr &msg_2);

  void lowFrequencyCB(const JointState::ConstSharedPtr &msg_1,
                      const JointState::ConstSharedPtr &msg_2);

  void singleArmHighFeqMsgCB(const JointState::ConstSharedPtr &msg);

  void singleArmLowFeqMsgCB(const JointState::ConstSharedPtr &msg);

  static bool aggregateJointState(const JointState::ConstSharedPtr &msg_1,
                                  const JointState::ConstSharedPtr &msg_2,
                                  JointState &aggregated);
};

} // namespace minder1_franka_interface
