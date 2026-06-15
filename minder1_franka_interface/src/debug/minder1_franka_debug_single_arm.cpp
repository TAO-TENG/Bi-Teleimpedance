// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <minder1_msgs/action/execute_cartesian_pose.hpp>
#include <minder1_msgs/action/execute_joint_positions.hpp>

#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

using namespace std::placeholders;
using ECP = minder1_msgs::action::ExecuteCartesianPose;
using EJP = minder1_msgs::action::ExecuteJointPositions;

using GoalHandleECP = rclcpp_action::ClientGoalHandle<ECP>;
using GoalHandleEJP = rclcpp_action::ClientGoalHandle<EJP>;

class JointPositionsClient final : public rclcpp::Node {
public:
  explicit JointPositionsClient(const std::string &arm_id)
      : Node("joint_positions_executor") {
    arm_id_ = std::make_shared<std::string>(arm_id);

    const auto action_topic =
        "/" + *arm_id_ + "/control_interface/execute/joint/positions";
    arm_client_ptr_ = rclcpp_action::create_client<EJP>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(), action_topic);

    RCLCPP_INFO(this->get_logger(),
                "Connecting to action server at %s (timeout=10s)",
                action_topic.c_str());
    if (!arm_client_ptr_->wait_for_action_server(std::chrono::seconds(10))) {
      throw std::runtime_error("Cannot connect to action server");
    }
    RCLCPP_INFO(this->get_logger(), "Connected");
  }

  void spin() { rclcpp::spin(this->get_node_base_interface()); }

  void sendGoal(const EJP::Goal &goal_msg) {
    auto send_goal_options = rclcpp_action::Client<EJP>::SendGoalOptions();
    send_goal_options.result_callback =
        std::bind(&JointPositionsClient::armResultCb, this, _1);
    arm_client_ptr_->async_send_goal(goal_msg, send_goal_options);
  }

private:
  std::shared_ptr<std::string> arm_id_;
  rclcpp_action::Client<EJP>::SharedPtr arm_client_ptr_;

  void armResultCb(const GoalHandleEJP::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "%s: SUCCESS", arm_id_->c_str());
      break;
    case rclcpp_action::ResultCode::ABORTED:
      RCLCPP_WARN(this->get_logger(), "%s: ABORTED", arm_id_->c_str());
      return;
    case rclcpp_action::ResultCode::CANCELED:
      RCLCPP_WARN(this->get_logger(), "%s: CANCELED", arm_id_->c_str());
      return;
    default:
      return;
    }
  }
};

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

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto nh = rclcpp::Node::make_shared("minder1_franka_debug");

  const std::string arm_id = nh->declare_parameter("arm_id", "?");
  RCLCPP_INFO(nh->get_logger(), "arm_id set as: %s", arm_id.c_str());

  const std::string client_id = nh->declare_parameter("client_id", "?");
  RCLCPP_INFO(nh->get_logger(), "client_id set as: %s", client_id.c_str());

  if (client_id == "jp") {
    auto client = std::make_shared<JointPositionsClient>(arm_id);
    auto cb_thread = std::thread(&JointPositionsClient::spin, client);
    RCLCPP_INFO(nh->get_logger(), "Joint positions client started");

    auto goal_msg = EJP::Goal();
    goal_msg.group_name = arm_id;
    goal_msg.goal_type = EJP::Goal::HOME;
    goal_msg.goal_positions = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -0.2};
    goal_msg.tolerance = EJP::Goal::DEFAULT_TOL;

    client->sendGoal(goal_msg);
    cb_thread.join();
  } else if (client_id == "cp") {
    RCLCPP_INFO(nh->get_logger(), "Cartesian pose client started");
  } else if (client_id == "jt") {
    RCLCPP_INFO(nh->get_logger(), "Joint torques client started");
  } else {
    RCLCPP_WARN(nh->get_logger(), "Unknown client id: %s", client_id.c_str());
    rclcpp::shutdown();
    return 0;
  }

  // const rclcpp_action::Client<ECP>::SharedPtr client_ptr_ =
  //     rclcpp_action::create_client<ECP>(
  //         nh->get_node_base_interface(), nh->get_node_graph_interface(),
  //         nh->get_node_logging_interface(),
  //         nh->get_node_waitables_interface(),
  //         "/control_interface/execute/cartesian/pose");
  // const rclcpp_action::Client<EJP>::SharedPtr client_ptr_ =
  //     rclcpp_action::create_client<EJP>(
  //         nh->get_node_base_interface(), nh->get_node_graph_interface(),
  //         nh->get_node_logging_interface(),
  //         nh->get_node_waitables_interface(),
  //         "/right_arm/control_interface/execute/joint/positions");

  // auto goal_msg = minder1_msgs::action::ExecuteCartesianPose::Goal();
  // goal_msg.group_name = "left_arm";
  //
  // auto send_goal_options = rclcpp_action::Client<
  //     minder1_msgs::action::ExecuteCartesianPose>::SendGoalOptions();
  // // send_goal_options.goal_response_callback = goal_response_callback;
  // send_goal_options.feedback_callback = feedback_callback;
  // send_goal_options.result_callback = result_callback;
  // client_ptr_->async_send_goal(goal_msg, send_goal_options);

  rclcpp::shutdown();
  return 0;
}
