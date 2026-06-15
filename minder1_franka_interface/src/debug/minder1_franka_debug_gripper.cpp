// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <thread>

#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>

#include <minder1_franka_interface/sdl2_interface.hpp>

using namespace minder1_franka_interface;
using Grasp = franka_msgs::action::Grasp;
using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

using Move = franka_msgs::action::Move;
using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;

using UInt8 = std_msgs::msg::UInt8;

namespace minder1_franka_debug {

class GripperDebugger final : public rclcpp::Node {

  static constexpr double kDefaultGraspForce = 30; // N
  static constexpr double kDefaultSpeed = 0.5;     // m/s

public:
  GripperDebugger() : Node("minder1_debug_gripper") {
    sdl_interface_ = std::make_shared<SDL2Interface>();

    local_system_status_ = std::make_shared<bool>(false);
    status_publisher_ptr_ =
        this->create_publisher<std_msgs::msg::Header>("/recording_status", 10);

    is_left_hand_grasping_ = std::make_shared<bool>(false);
    is_right_hand_grasping_ = std::make_shared<bool>(false);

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

    left_hand_move_client_ptr_ = rclcpp_action::create_client<Move>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/left_arm/franka_gripper_interface/move");

    right_hand_move_client_ptr_ = rclcpp_action::create_client<Move>(
        this->get_node_base_interface(), this->get_node_graph_interface(),
        this->get_node_logging_interface(),
        this->get_node_waitables_interface(),
        "/right_arm/franka_gripper_interface/move");

    left_hand_done_ = std::make_shared<bool>(false);
    right_hand_done_ = std::make_shared<bool>(false);

    left_can_take_cmds_ = std::make_shared<bool>(true);
    right_can_take_cmds_ = std::make_shared<bool>(true);

    debug_cmd_subscriber_ = this->create_subscription<UInt8>(
        "~/debug_cmd", 10, [this](const UInt8 &msg) { debugCmdCb(msg); });
  }

  void startSDL2() const { sdl_interface_->start(); }

  void startSystemStatusMonitoring() const {
    while (rclcpp::ok()) {
      if (sdl_interface_->isRecordingActivated()) {
        if (!*local_system_status_) {
          std_msgs::msg::Header msg;
          msg.stamp = this->now();
          msg.frame_id = "start";
          *local_system_status_ = true;
          status_publisher_ptr_->publish(msg);
        }
      } else {
        if (*local_system_status_) {
          std_msgs::msg::Header msg;
          msg.stamp = this->now();
          msg.frame_id = "stop";
          *local_system_status_ = false;
          status_publisher_ptr_->publish(msg);
        }
      }
    }
  }

  void startLeft() {
    while (rclcpp::ok()) {
      std::this_thread::sleep_for(
          std::chrono::milliseconds(10)); // Sleep to avoid busy-waiting

      if (!*left_can_take_cmds_) {
        continue;
      }

      if (sdl_interface_->isLeftActive() && !*is_left_hand_grasping_) {
        // Let left hand grasp
        *left_can_take_cmds_ = false;
        *left_hand_done_ = false;
        *is_left_hand_grasping_ = true;
        sendHandGraspGoal(0, kDefaultSpeed, kDefaultGraspForce, true);
      }
      if (!sdl_interface_->isLeftActive() && *is_left_hand_grasping_) {
        // Left hand release
        *left_can_take_cmds_ = false;
        *left_hand_done_ = false;
        *is_left_hand_grasping_ = false;
        sendHandGraspGoal(0.08, kDefaultSpeed, 1, true);
      }
    }
  }

  void startRight() {
    while (rclcpp::ok()) {
      std::this_thread::sleep_for(
          std::chrono::milliseconds(10)); // Sleep to avoid busy-waiting

      if (!*right_can_take_cmds_) {
        continue;
      }

      if (sdl_interface_->isRightActive() && !*is_right_hand_grasping_) {
        // Right hand grasp
        *right_can_take_cmds_ = false;
        *right_hand_done_ = false;
        *is_right_hand_grasping_ = true;
        sendHandGraspGoal(0, kDefaultSpeed, kDefaultGraspForce, false);
      }
      if (!sdl_interface_->isRightActive() && *is_right_hand_grasping_) {
        // Right hand release
        *right_can_take_cmds_ = false;
        *right_hand_done_ = false;
        *is_right_hand_grasping_ = false;
        sendHandGraspGoal(0.08, kDefaultSpeed, 1, false);
      }
    }
  }

  void cancelLastGraspGoal(const bool &is_left) {
    if (is_left) {
      left_hand_grasp_client_ptr_->async_cancel_all_goals();
    } else {
      right_hand_grasp_client_ptr_->async_cancel_all_goals();
    }
  }

  void sendHandGraspGoalNonBlock(const double &width, const double &speed,
                                 const double &force, const bool &is_left) {
    Grasp::Goal grasp_msg;
    grasp_msg.width = width;
    grasp_msg.speed = speed;
    grasp_msg.force = force;
    grasp_msg.epsilon.inner = 0.001;
    grasp_msg.epsilon.outer = 0.001;
    auto options = rclcpp_action::Client<Grasp>::SendGoalOptions();
    if (is_left) {
      options.result_callback =
          [this](const GoalHandleGrasp::WrappedResult &result) {
            leftHandGraspResultCb(result);
          };
      left_hand_grasp_client_ptr_->async_send_goal(grasp_msg, options);
      RCLCPP_INFO(this->get_logger(),
                  "Sending grasp goal for the left gripper");
    } else {
      options.result_callback =
          [this](const GoalHandleGrasp::WrappedResult &result) {
            rightHandGraspResultCb(result);
          };
      right_hand_grasp_client_ptr_->async_send_goal(grasp_msg, options);
      RCLCPP_INFO(this->get_logger(),
                  "Sending grasp goal for the right gripper");
    }
  }

  void sendHandMoveGoalNonBlock(const double &width, const double &speed,
                                const bool &is_left) {
    Move::Goal msg;
    msg.width = width;
    msg.speed = speed;
    auto options = rclcpp_action::Client<Move>::SendGoalOptions();
    if (is_left) {
      options.result_callback =
          [this](const GoalHandleMove::WrappedResult &result) {
            leftHandMoveResultCb(result);
          };
      left_hand_move_client_ptr_->async_send_goal(msg, options);
      RCLCPP_INFO(this->get_logger(),
                  "Sending move goal for the left gripper");
    } else {
      options.result_callback =
          [this](const GoalHandleMove::WrappedResult &result) {
            rightHandMoveResultCb(result);
          };
      right_hand_move_client_ptr_->async_send_goal(msg, options);
      RCLCPP_INFO(this->get_logger(),
                  "Sending move goal for the right gripper");
    }
  }

  void sendHandGraspGoal(const double &width, const double &speed,
                         const double &force, const bool &is_left) {
    Grasp::Goal grasp_msg;
    grasp_msg.width = width;
    grasp_msg.speed = speed;
    grasp_msg.force = force;
    grasp_msg.epsilon.inner = 0.08;
    grasp_msg.epsilon.outer = 0.08;
    auto options = rclcpp_action::Client<Grasp>::SendGoalOptions();
    if (is_left) {
      options.result_callback =
          [this](const GoalHandleGrasp::WrappedResult &result) {
            leftHandGraspResultCb(result);
          };
      left_hand_grasp_client_ptr_->async_send_goal(grasp_msg, options);
      RCLCPP_INFO(this->get_logger(),
                  "Sending grasp goal for the left gripper");
      sdl_interface_->pauseLeft();
      checkLeftContinue();
      sdl_interface_->resumeLeft();
    } else {
      options.result_callback =
          [this](const GoalHandleGrasp::WrappedResult &result) {
            rightHandGraspResultCb(result);
          };
      right_hand_grasp_client_ptr_->async_send_goal(grasp_msg, options);
      RCLCPP_INFO(this->get_logger(),
                  "Sending grasp goal for the right gripper");
      sdl_interface_->pauseRight();
      checkRightContinue();
      sdl_interface_->resumeRight();
    }
  }

  void leftHandMoveResultCb(const GoalHandleMove::WrappedResult &result) {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Left hand move SUCCESS" << std::endl;
      *left_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Left hand move ABORTED" << std::endl;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Left hand move CANCELED" << std::endl;
      return;
    default:
      throw std::runtime_error("Left hand move FAILED");
    }
  }

  void rightHandMoveResultCb(const GoalHandleMove::WrappedResult &result) {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Right hand move SUCCESS" << std::endl;
      *right_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Right hand move ABORTED" << std::endl;
      *right_hand_done_ = true;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Right hand move CANCELED" << std::endl;
      *right_hand_done_ = true;
      return;
    default:
      throw std::runtime_error("Right hand move FAILED");
    }
  }

  void
  leftHandGraspResultCb(const GoalHandleGrasp::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Left hand grasp SUCCESS" << std::endl;
      *left_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Left hand grasp ABORTED" << std::endl;
      *left_hand_done_ = true;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Left hand grasp CANCELED" << std::endl;
      *left_hand_done_ = true;
      return;
    default:
      throw std::runtime_error("Left hand grasp FAILED");
    }
  }

  void
  rightHandGraspResultCb(const GoalHandleGrasp::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      std::cout << "Right hand grasp SUCCESS" << std::endl;
      *right_hand_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Right hand grasp ABORTED" << std::endl;
      *right_hand_done_ = true;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Right hand grasp CANCELED" << std::endl;
      *right_hand_done_ = true;
      return;
    default:
      throw std::runtime_error("Right hand grasp FAILED");
    }
  }

private:
  std::shared_ptr<SDL2Interface> sdl_interface_;

  rclcpp_action::Client<Move>::SharedPtr left_hand_move_client_ptr_;
  rclcpp_action::Client<Move>::SharedPtr right_hand_move_client_ptr_;

  rclcpp_action::Client<Grasp>::SharedPtr left_hand_grasp_client_ptr_;
  rclcpp_action::Client<Grasp>::SharedPtr right_hand_grasp_client_ptr_;

  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr status_publisher_ptr_;

  std::shared_ptr<bool> local_system_status_;

  std::shared_ptr<bool> is_left_hand_grasping_;
  std::shared_ptr<bool> is_right_hand_grasping_;

  std::shared_ptr<bool> left_hand_done_;
  std::shared_ptr<bool> right_hand_done_;

  std::shared_ptr<bool> left_can_take_cmds_;
  std::shared_ptr<bool> right_can_take_cmds_;

  rclcpp::Subscription<UInt8>::SharedPtr debug_cmd_subscriber_;

  void checkLeftContinue() const {
    while (rclcpp::ok()) {
      if (*left_hand_done_) {
        *left_hand_done_ = false;
        *left_can_take_cmds_ = true;
        break;
      }
      std::this_thread::sleep_for(
          std::chrono::milliseconds(10)); // Sleep to avoid busy-waiting
    }
  }

  void checkRightContinue() const {
    while (rclcpp::ok()) {
      if (*right_hand_done_) {
        *right_hand_done_ = false;
        *right_can_take_cmds_ = true;
        break;
      }
      std::this_thread::sleep_for(
          std::chrono::milliseconds(10)); // Sleep to avoid busy-waiting
    }
  }

  void testLeftHand() {
    // sendHandGraspGoalNonBlock(0.04, kDefaultSpeed, kDefaultGraspForce, true);
    for (int i = 0; i < 10; i++) {
      //cancelLastGraspGoal(true);
      // sendHandGraspGoalNonBlock(0.08 - i * 0.008, kDefaultSpeed,
      //                           kDefaultGraspForce, true);
      sendHandMoveGoalNonBlock(0.08 - i * 0.008, kDefaultSpeed, true);
      RCLCPP_INFO(this->get_logger(), "Step %i executed", i);
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
  }

  void debugCmdCb(const UInt8 &msg) {
    if (msg.data == 0) {
      testLeftHand();
    }
  }
};
} // namespace minder1_franka_debug

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  using namespace minder1_franka_debug;
  rclcpp::executors::MultiThreadedExecutor executor;
  const auto gripper_helper = std::make_shared<GripperDebugger>();

  auto sdl2_start = std::thread(&GripperDebugger::startSDL2, gripper_helper);
  auto monitor_start = std::thread(
      &GripperDebugger::startSystemStatusMonitoring, gripper_helper);
  auto left_start = std::thread(&GripperDebugger::startLeft, gripper_helper);
  auto right_start = std::thread(&GripperDebugger::startRight, gripper_helper);

  executor.add_node(gripper_helper);
  executor.spin();

  sdl2_start.join();
  monitor_start.join();
  left_start.join();
  right_start.join();

  rclcpp::shutdown();
  return 0;
}