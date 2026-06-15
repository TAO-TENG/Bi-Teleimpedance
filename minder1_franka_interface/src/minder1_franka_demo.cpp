// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <minder1_msgs/action/execute_joint_positions.hpp>

#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/homing.hpp>
#include <franka_msgs/action/move.hpp>

using namespace std::chrono_literals;
using namespace std::placeholders;
using EJP = minder1_msgs::action::ExecuteJointPositions;
using GoalHandleEJP = rclcpp_action::ClientGoalHandle<EJP>;

using Homing = franka_msgs::action::Homing;
using GoalHandleHoming = rclcpp_action::ClientGoalHandle<Homing>;

using Grasp = franka_msgs::action::Grasp;
using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

using Move = franka_msgs::action::Move;
using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;

class MultiGoalExecutor : public rclcpp::Node {
public:
  MultiGoalExecutor() : Node("multi_goal_executor") {
    left_arm_client_ptr_ = rclcpp_action::create_client<EJP>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/left_arm/control_interface/execute/joint/positions");

    right_arm_client_ptr_ = rclcpp_action::create_client<EJP>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/right_arm/control_interface/execute/joint/positions");

    left_hand_homing_client_ptr_ = rclcpp_action::create_client<Homing>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/left_arm/franka_gripper_interface/homing");

    right_hand_homing_client_ptr_ = rclcpp_action::create_client<Homing>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/right_arm/franka_gripper_interface/homing");

    left_hand_grasp_client_ptr_ = rclcpp_action::create_client<Grasp>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/left_arm/franka_gripper_interface/grasp");

    right_hand_grasp_client_ptr_ = rclcpp_action::create_client<Grasp>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/right_arm/franka_gripper_interface/grasp");

    left_arm_done_ = std::make_shared<bool>(false);
    right_arm_done_ = std::make_shared<bool>(false);

    left_hand_done_ = std::make_shared<bool>(false);
    right_hand_done_ = std::make_shared<bool>(false);

    continue_ = std::make_shared<bool>(false);
  }

  static void buildArmGoal(const std::string &group_name, const int &goal_type,
                           const std::vector<double> &goal_positions,
                           EJP::Goal &goal_msg) {
    goal_msg.group_name = group_name;
    goal_msg.goal_type = goal_type;
    goal_msg.goal_positions = goal_positions;
    goal_msg.tolerance = EJP::Goal::DEFAULT_TOL;
  }

  static void buildHandMoveGoal(Move::Goal &goal_msg, const double &width) {
    goal_msg.width = width;
    goal_msg.speed = 0.2;
  }

  bool sendArmGoal(const EJP::Goal &left_goal_msg,
                   const EJP::Goal &right_goal_msg) const {
    // DO NOT add const to these options
    auto left_options = rclcpp_action::Client<
        minder1_msgs::action::ExecuteJointPositions>::SendGoalOptions();
    auto right_options = rclcpp_action::Client<EJP>::SendGoalOptions();

    left_options.result_callback =
        [this](const GoalHandleEJP::WrappedResult &result) {
          leftArmResultCb(result);
        };
    right_options.result_callback =
        [this](const GoalHandleEJP::WrappedResult &result) {
          rightArmResultCb(result);
        };

    if (!left_arm_client_ptr_->wait_for_action_server(1s) ||
        !right_arm_client_ptr_->wait_for_action_server(1s)) {
      return false;
    }

    left_arm_client_ptr_->async_send_goal(left_goal_msg, left_options);
    right_arm_client_ptr_->async_send_goal(right_goal_msg, right_options);

    checkContinue();
    return true;
  }

  bool sendHandHomingGoal(const Homing::Goal &left_goal_msg,
                          const Homing::Goal &right_goal_msg) {
    auto left_options = rclcpp_action::Client<Homing>::SendGoalOptions();
    auto right_options = rclcpp_action::Client<Homing>::SendGoalOptions();
    left_options.result_callback =
        [this](const GoalHandleHoming::WrappedResult &result) {
          leftHandHomingResultCb(result);
        };
    right_options.result_callback =
        [this](const GoalHandleHoming::WrappedResult &result) {
          rightHandHomingResultCb(result);
        };

    if (!left_hand_homing_client_ptr_->wait_for_action_server(1s) ||
        !right_hand_homing_client_ptr_->wait_for_action_server(1s)) {
      RCLCPP_ERROR(this->get_logger(),
                   "Wait for gripper homing action server failed");
      return false;
    }

    left_hand_homing_client_ptr_->async_send_goal(left_goal_msg, left_options);
    right_hand_homing_client_ptr_->async_send_goal(right_goal_msg,
                                                   right_options);

    checkContinue();
    return true;
  }

  void sendHandGraspGoal(const double &width, const double &speed,
                         const bool &is_left) {
    Grasp::Goal grasp_msg;
    grasp_msg.width = width;
    grasp_msg.speed = speed;
    grasp_msg.force = 5.0;
    grasp_msg.epsilon.inner = 0.08;
    grasp_msg.epsilon.outer = 0.08;
    auto options = rclcpp_action::Client<Grasp>::SendGoalOptions();
    if (is_left) {
      options.result_callback =
          [this](const GoalHandleGrasp::WrappedResult &result) {
            leftHandGraspResultCb(result);
          };
      left_hand_grasp_client_ptr_->async_send_goal(grasp_msg, options);
    } else {
      options.result_callback =
          [this](const GoalHandleGrasp::WrappedResult &result) {
            rightHandGraspResultCb(result);
          };
      right_hand_grasp_client_ptr_->async_send_goal(grasp_msg, options);
    }

    checkContinue();
  }

  void leftArmResultCb(const GoalHandleEJP::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Left arm SUCCESS" << std::endl;
      *left_arm_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Left arm ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Left arm CANCELED" << std::endl;
      return;
    default:
      return;
    }
  }

  void rightArmResultCb(const GoalHandleEJP::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Right arm SUCCESS" << std::endl;
      *right_arm_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Right arm ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Right arm CANCELED" << std::endl;
      return;
    default:
      return;
    }
  }

  void leftHandHomingResultCb(const GoalHandleHoming::WrappedResult &result) {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Left hand homing SUCCESS" << std::endl;
      *left_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Left hand homing ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Left hand homing CANCELED" << std::endl;
      return;
    default:
      return;
    }
  }

  void rightHandHomingResultCb(const GoalHandleHoming::WrappedResult &result) {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Right hand homing SUCCESS" << std::endl;
      *right_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Right hand homing ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Right hand homing CANCELED" << std::endl;
      return;
    default:
      return;
    }
  }

  void leftHandGraspResultCb(const GoalHandleGrasp::WrappedResult &result) {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Left hand grasp SUCCESS" << std::endl;
      *left_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Left hand grasp ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Left hand grasp CANCELED" << std::endl;
      return;
    default:
      return;
    }
  }

  void rightHandGraspResultCb(const GoalHandleGrasp::WrappedResult &result) {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Right hand grasp SUCCESS" << std::endl;
      *right_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Right hand grasp ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Right hand grasp CANCELED" << std::endl;
      return;
    default:
      return;
    }
  }

  void waitForArmSuccess() const {
    while (rclcpp::ok()) {
      if (*left_arm_done_ && *right_arm_done_) {
        *continue_ = true;
        *left_arm_done_ = false;
        *right_arm_done_ = false;
        RCLCPP_INFO(this->get_logger(), "Both arm finished, continue!");
      }
      std::this_thread::sleep_for(
          std::chrono::milliseconds(100)); // Sleep to avoid busy-waiting
    }
  }

  void waitForHandSuccess() const {
    while (rclcpp::ok()) {
      if (*left_hand_done_ && *right_hand_done_) {
        *continue_ = true;
        *left_hand_done_ = false;
        *right_hand_done_ = false;
        RCLCPP_INFO(this->get_logger(), "Both hand finished, continue!");
      }
      std::this_thread::sleep_for(
          std::chrono::milliseconds(100)); // Sleep to avoid busy-waiting
    }
  }

  void spin() { rclcpp::spin(this->get_node_base_interface()); }

  void setHandDone(const bool &is_left) {
    if (is_left) {
      *left_hand_done_ = true;
    } else {
      *right_hand_done_ = true;
    }
  }

private:
  rclcpp_action::Client<EJP>::SharedPtr left_arm_client_ptr_;
  rclcpp_action::Client<EJP>::SharedPtr right_arm_client_ptr_;

  rclcpp_action::Client<Homing>::SharedPtr left_hand_homing_client_ptr_;
  rclcpp_action::Client<Homing>::SharedPtr right_hand_homing_client_ptr_;

  rclcpp_action::Client<Grasp>::SharedPtr left_hand_grasp_client_ptr_;
  rclcpp_action::Client<Grasp>::SharedPtr right_hand_grasp_client_ptr_;

  std::shared_ptr<bool> left_arm_done_;
  std::shared_ptr<bool> right_arm_done_;

  std::shared_ptr<bool> left_hand_done_;
  std::shared_ptr<bool> right_hand_done_;

  std::shared_ptr<bool> continue_;

  void checkContinue() const {
    while (rclcpp::ok()) {
      if (*continue_) {
        *continue_ = false;
        break;
      }
      std::this_thread::sleep_for(
          std::chrono::milliseconds(100)); // Sleep to avoid busy-waiting
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto mg_executor = std::make_shared<MultiGoalExecutor>();

  auto check_arm_thread =
      std::thread(&MultiGoalExecutor::waitForArmSuccess, mg_executor);

  auto check_hand_thread =
      std::thread(&MultiGoalExecutor::waitForHandSuccess, mg_executor);

  auto cb_thread = std::thread(&MultiGoalExecutor::spin, mg_executor);

  Homing::Goal left_homing_msg;
  Homing::Goal right_homing_msg;
  if (!mg_executor->sendHandHomingGoal(left_homing_msg, right_homing_msg)) {
    check_arm_thread.join();
    cb_thread.join();
    rclcpp::shutdown();
    return -1;
  }

  EJP::Goal left_arm_goal_msg;
  MultiGoalExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                  {0, 0, 0, 0, 0, 0, 0}, left_arm_goal_msg);
  EJP::Goal right_arm_goal_msg;
  MultiGoalExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                  {0, 0, 0, 0, 0, 0, 0}, right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal("left_arm", EJP::Goal::RELATIVE,
                                  {0, 0, 0, 0, 0, 0, -1}, left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal("right_arm", EJP::Goal::RELATIVE,
                                  {0, 0, 0, 0, 0, 0, 1}, right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0.4678, 0.2037, -0.0187, -2.2082, -1.1684, 1.2879, 0.1601},
      left_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {-0.0032, 0.2214, -0.4476, -2.1731, 1.1685, 1.3160, 1.4288},
      right_arm_goal_msg);

  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0.4347, 0.7172, -0.0386, -2.0472, -1.1661, 1.3979, 0.5131},
      left_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {-0.0141, 0.6794, -0.3784, -2.0689, 1.2952, 1.3487, 1.0753},
      right_arm_goal_msg);

  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  mg_executor->setHandDone(false);
  mg_executor->sendHandGraspGoal(0, 0.2, true);

  mg_executor->setHandDone(true);
  mg_executor->sendHandGraspGoal(0, 0.2, false);

  MultiGoalExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0.387543, 0.38517, -0.0589401, -2.22057, -1.21897, 1.37051, 0.331112},
      left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {-0.0137854, 0.387415, -0.382801, -2.19193, 1.24362, 1.29957, 1.27574},
      right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal("left_arm", EJP::Goal::RELATIVE,
                                  {0, 0, 0, 0, 0, 0, 0}, left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0.54793, 0.194025, -0.35351, -2.41073, 1.71929, 1.66108, 1.28991},
      right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  MultiGoalExecutor::buildArmGoal("left_arm", EJP::Goal::RELATIVE,
                                  {0, 0, 0, 0, 0, 0, 0}, left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0.545422, 0.48558, -0.349539, -2.33391, 1.78237, 1.60901, 1.19758},
      right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  mg_executor->setHandDone(true);
  mg_executor->sendHandGraspGoal(0.08, 0.2, false);

  // left pre-release, right fall back from release
  MultiGoalExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {-0.0698347, 0.36971, -0.116218, -2.34295, -1.66203, 1.71477, 0.41947},
      left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0.54793, 0.194025, -0.35351, -2.41073, 1.71929, 1.66108, 1.28991},
      right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  // left to release, right keep
  MultiGoalExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {-0.0685507, 0.522551, -0.115947, -2.27018, -1.66034, 1.71436, 0.506961},
      left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal("right_arm", EJP::Goal::RELATIVE,
                                  {0, 0, 0, 0, 0, 0, 0}, right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  // left hand release
  mg_executor->setHandDone(false);
  mg_executor->sendHandGraspGoal(0.08, 0.2, true);

  // left fall back to pre-release
  MultiGoalExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {-0.0698347, 0.36971, -0.116218, -2.34295, -1.66203, 1.71477, 0.41947},
      left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal("right_arm", EJP::Goal::RELATIVE,
                                  {0, 0, 0, 0, 0, 0, 0}, right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  // All back to home
  MultiGoalExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                  {0, 0, 0, 0, 0, 0, 0}, left_arm_goal_msg);
  MultiGoalExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                  {0, 0, 0, 0, 0, 0, 0}, right_arm_goal_msg);
  mg_executor->sendArmGoal(left_arm_goal_msg, right_arm_goal_msg);

  check_arm_thread.join();
  cb_thread.join();
  rclcpp::shutdown();
  return 0;
}
