// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <minder1_msgs/action/execute_joint_waypoints.hpp>

using namespace std::placeholders;
using EJW = minder1_msgs::action::ExecuteJointWaypoints;

using GoalHandleEJW = rclcpp_action::ClientGoalHandle<EJW>;

// void goal_response_callback(
//     std::shared_future<GoalHandleECP::SharedPtr> future) {
//   auto goal_handle = future.get();
// }
//
// void feedback_callback(const GoalHandleECP::SharedPtr &,
//                        const std::shared_ptr<const ECP::Feedback> feedback) {
//   std::stringstream ss;
//   ss << "Next number in sequence received: ";
// }
//
// void result_callback(const GoalHandleECP::WrappedResult &result) {
//   switch (result.code) {
//   case rclcpp_action::ResultCode::SUCCEEDED:
//     std::cout << "SUCCESS" << std::endl;
//     break;
//   case rclcpp_action::ResultCode::ABORTED:
//     std::cout << "ABORTED" << std::endl;
//     return;
//   case rclcpp_action::ResultCode::CANCELED:
//     std::cout << "CANCELED" << std::endl;
//     return;
//   default:
//     return;
//   }
//   std::stringstream ss;
//   ss << "Result received: ";
// }

void goal_response_callback(
    rclcpp_action::ClientGoalHandle<
        minder1_msgs::action::ExecuteJointWaypoints>::SharedPtr future) {
  auto goal_handle = future.get();
}

void feedback_callback(const GoalHandleEJW::SharedPtr &,
                       const std::shared_ptr<const EJW::Feedback> &feedback) {}

void result_callback(const GoalHandleEJW::WrappedResult &result) {
  switch (result.code) {
  case rclcpp_action::ResultCode::SUCCEEDED:
    std::cout << "SUCCESS" << std::endl;
    break;
  case rclcpp_action::ResultCode::ABORTED:
    std::cout << "ABORTED" << std::endl;
    return;
  case rclcpp_action::ResultCode::CANCELED:
    std::cout << "CANCELED" << std::endl;
    return;
  default:
    return;
  }
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto nh = rclcpp::Node::make_shared("minder1_franka_debug_jw");

  const rclcpp_action::Client<EJW>::SharedPtr client_ptr_ =
      rclcpp_action::create_client<EJW>(
          nh->get_node_base_interface(), nh->get_node_graph_interface(),
          nh->get_node_logging_interface(), nh->get_node_waitables_interface(),
          "/right_arm/control_interface/execute/joint/waypoints");

  client_ptr_->wait_for_action_server(std::chrono::duration<double>(5));

  auto goal_msg = EJW::Goal();
  goal_msg.trajectory.joint_names = {"right_arm_joint1", "right_arm_joint2",
                                     "right_arm_joint3", "right_arm_joint4",
                                     "right_arm_joint5", "right_arm_joint6",
                                     "right_arm_joint7"};
  goal_msg.allow_optimization = true;
  goal_msg.visualize_only = false;

  // Home
  auto p1 = trajectory_msgs::msg::JointTrajectoryPoint();
  p1.positions = {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4};
  p1.time_from_start = rclcpp::Duration::from_seconds(5.0);

  auto p2 = trajectory_msgs::msg::JointTrajectoryPoint();
  p2.positions = {-0.0032, 0.2214, -0.4476, -2.1731, 1.1685, 1.3160, 1.4288};
  p2.time_from_start = rclcpp::Duration::from_seconds(10.0);

  auto p3 = trajectory_msgs::msg::JointTrajectoryPoint();
  p3.positions = {-0.0141, 0.6794, -0.3784, -2.0689, 1.2952, 1.3487, 1.0753};
  p3.time_from_start = rclcpp::Duration::from_seconds(15.0);

  auto p4 = trajectory_msgs::msg::JointTrajectoryPoint();
  p4.positions = {-0.0137854, 0.387415, -0.382801, -2.19193,
                  1.24362,    1.29957,  1.27574};
  p4.time_from_start = rclcpp::Duration::from_seconds(20.0);

  auto p5 = trajectory_msgs::msg::JointTrajectoryPoint();
  p5.positions = {0.54793, 0.194025, -0.35351, -2.41073,
                  1.71929, 1.66108,  1.28991};
  p5.time_from_start = rclcpp::Duration::from_seconds(25.0);

  auto p6 = trajectory_msgs::msg::JointTrajectoryPoint();
  p6.positions = {0.545422, 0.48558, -0.349539, -2.33391,
                  1.78237,  1.60901, 1.19758};
  p6.time_from_start = rclcpp::Duration::from_seconds(30.0);

  goal_msg.trajectory.points = {p1, p2, p3, p4, p5, p6};
  goal_msg.tolerance = EJW::Goal::DEFAULT_TOL;

  auto send_goal_options = rclcpp_action::Client<EJW>::SendGoalOptions();
  send_goal_options.goal_response_callback = goal_response_callback;
  send_goal_options.feedback_callback = feedback_callback;
  send_goal_options.result_callback = result_callback;
  client_ptr_->async_send_goal(goal_msg, send_goal_options);

  rclcpp::spin(nh);
  rclcpp::shutdown();
  return 0;
}
