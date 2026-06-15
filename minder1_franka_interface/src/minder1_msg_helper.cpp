// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/rclcpp.hpp>

#include <minder1_franka_interface/msg_aggregator.hpp>
#include <minder1_franka_interface/msg_converter.hpp>

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  rclcpp::executors::MultiThreadedExecutor executor;
  const auto msg_aggregator =
      std::make_shared<minder1_franka_interface::MsgAggregator>();
  executor.add_node(msg_aggregator);

  const auto msg_converter =
      std::make_shared<minder1_franka_interface::MsgConverter>();
  executor.add_node(msg_converter);

  executor.spin();
  rclcpp::shutdown();
  return 0;
}