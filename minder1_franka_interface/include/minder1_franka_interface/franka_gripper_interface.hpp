// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <atomic>
#include <functional>
#include <future>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <control_msgs/action/gripper_command.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/homing.hpp>
#include <franka_msgs/action/move.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace minder1_franka_interface {

class FrankaGripperInterface : public rclcpp::Node {
 public:
  using Trigger = std_srvs::srv::Trigger;
  using Bool = std_msgs::msg::Bool;
  using JointState = sensor_msgs::msg::JointState;
  using Homing = franka_msgs::action::Homing;
  using Move = franka_msgs::action::Move;
  using Grasp = franka_msgs::action::Grasp;
  using GripperCommand = control_msgs::action::GripperCommand;
  using GoalHandleHoming = rclcpp_action::ServerGoalHandle<Homing>;
  using GoalHandleMove = rclcpp_action::ServerGoalHandle<Move>;
  using GoalHandleGrasp = rclcpp_action::ServerGoalHandle<Grasp>;
  using GoalHandleGripperCommand = rclcpp_action::ServerGoalHandle<GripperCommand>;

  FrankaGripperInterface();

 private:
  static constexpr double k_default_grasp_epsilon = 0.005;
  static constexpr double k_default_speed = 0.1;
  static constexpr int k_default_state_publish_rate = 30;
  static constexpr int k_default_feedback_publish_rate = 10;

  enum class Task { kHoming, kMove, kGrasp, kGripperCommand };

  static std::string getTaskName(const Task task) {
    switch (task) {
      case Task::kHoming:
        return "Homing";
      case Task::kMove:
        return "Move";
      case Task::kGrasp:
        return "Grasping";
      case Task::kGripperCommand:
        return "GripperCommand";
      default:
        return "Unknown";
    }
  }

  template <typename T>
  static bool resultIsReady(const std::future<T>& future, const std::chrono::nanoseconds timeout) {
    return future.wait_for(timeout) == std::future_status::ready;
  }

  template <typename ActionT>
  std::function<std::shared_ptr<typename ActionT::Result>()> withResultGenerator(
      const std::function<bool()>& command_handler) {
    return [command_handler, this]() {
      auto result = std::make_shared<typename ActionT::Result>();
      try {
        result->success = command_handler();
      } catch (const franka::Exception& exception) {
        result->success = false;
        result->error = exception.what();
        RCLCPP_ERROR(this->get_logger(), "%s", exception.what());
      }
      return result;
    };
  }

  template <typename ActionT>
  void executeCommand(const std::shared_ptr<rclcpp_action::ServerGoalHandle<ActionT>>& goal_handle,
                      const Task task, const std::function<bool()>& command_handler) {
    const auto kTaskName = getTaskName(task);
    RCLCPP_INFO(this->get_logger(), "Gripper %s...", kTaskName.c_str());
    auto command_execution_thread = withResultGenerator<ActionT>(command_handler);
    std::future<std::shared_ptr<typename ActionT::Result>> result_future =
        std::async(std::launch::async, command_execution_thread);
    while (!resultIsReady(result_future, *future_wait_timeout_) && rclcpp::ok()) {
      if (goal_handle->is_canceling()) {
        gripper_->stop();
        auto result = result_future.get();
        RCLCPP_WARN(get_logger(), "Gripper %s canceled", kTaskName.c_str());
        goal_handle->canceled(result);
        return;
      }
    }
    if (rclcpp::ok()) {
      auto result = result_future.get();
      if (result->success) {
        RCLCPP_INFO(get_logger(), "Gripper %s succeeded", kTaskName.c_str());
        goal_handle->succeed(result);
      } else {
        RCLCPP_WARN(get_logger(), "Gripper %s failed", kTaskName.c_str());
        goal_handle->abort(result);
      }
    }
  }

  rclcpp_action::GoalResponse handleGoal(Task task);
  rclcpp_action::CancelResponse handleCancel(Task task) const;

  void executeHoming(const std::shared_ptr<GoalHandleHoming>& goal_handle);
  void executeMove(const std::shared_ptr<GoalHandleMove>& goal_handle);
  void executeGrasp(const std::shared_ptr<GoalHandleGrasp>& goal_handle);
  void onExecuteGripperCommand(const std::shared_ptr<GoalHandleGripperCommand>& goal_handle);
  void executeGripperCommand(const std::shared_ptr<GoalHandleGripperCommand>& goal_handle,
                             const std::function<bool()>& command_handler);

  void stopServiceCallback(const std::shared_ptr<Trigger::Response>& response);
  void publishGripperState();
  void publishGripperCommandFeedback(const std::shared_ptr<GoalHandleGripperCommand>& goal_handle);

  // Gripper
  std::unique_ptr<franka::Gripper> gripper_;
  std::shared_ptr<franka::GripperState> current_gripper_state_;
  std::mutex gripper_state_mutex_;

  // Grasp preemption
  std::mutex current_goal_mutex_;
  std::mutex grasp_execution_mutex_;
  std::shared_ptr<GoalHandleGrasp> current_grasp_goal_handle_;
  std::atomic<bool> cancel_current_grasp_{false};

  // Parameters
  std::shared_ptr<double> default_speed_;
  std::shared_ptr<double> default_epsilon_inner_;
  std::shared_ptr<double> default_epsilon_outer_;
  std::shared_ptr<std::vector<std::string>> gripper_joint_names_;
  std::shared_ptr<std::chrono::nanoseconds> future_wait_timeout_;

  // Services
  rclcpp::Service<Trigger>::SharedPtr stop_service_;

  // Action servers
  rclcpp_action::Server<Homing>::SharedPtr homing_server_;
  rclcpp_action::Server<Move>::SharedPtr move_server_;
  rclcpp_action::Server<Grasp>::SharedPtr grasp_server_;
  rclcpp_action::Server<GripperCommand>::SharedPtr gripper_command_server_;

  // Publishers
  rclcpp::Publisher<JointState>::SharedPtr joint_states_publisher_;
  rclcpp::Publisher<Bool>::SharedPtr state_publisher_;

  // Timer
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace minder1_franka_interface