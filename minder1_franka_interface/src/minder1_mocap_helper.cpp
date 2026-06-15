// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/rclcpp.hpp>
#include <thread>

#include <minder1_franka_interface/mocap_interface.hpp>

using namespace minder1_franka_interface;

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  rclcpp::executors::MultiThreadedExecutor executor;
  std::thread check_thread;
  const auto mocap_interface = std::make_shared<MocapInterface>();

  check_thread =
      std::thread(&MocapInterface::start, mocap_interface);

  executor.add_node(mocap_interface);
  executor.spin();

  check_thread.join();
  rclcpp::shutdown();
  return 0;
}