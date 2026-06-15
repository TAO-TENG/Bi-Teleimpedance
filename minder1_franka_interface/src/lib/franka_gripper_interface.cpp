// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include "minder1_franka_interface/franka_gripper_interface.hpp"

namespace minder1_franka_interface {

FrankaGripperInterface::FrankaGripperInterface()
    : Node("franka_gripper_interface") {
  this->declare_parameter("robot_ip", "?");
  this->declare_parameter("default_grasp_epsilon.inner", k_default_grasp_epsilon);
  this->declare_parameter("default_grasp_epsilon.outer", k_default_grasp_epsilon);
  this->declare_parameter("default_speed", k_default_speed);
  this->declare_parameter("gripper_joint_names", std::vector<std::string>());
  this->declare_parameter("state_publish_rate", k_default_state_publish_rate);
  this->declare_parameter("feedback_publish_rate", k_default_feedback_publish_rate);

  std::string robot_ip;
  if (!this->get_parameter<std::string>("robot_ip", robot_ip)) {
    RCLCPP_FATAL(this->get_logger(), "Parameter 'robot_ip' not set");
    throw std::invalid_argument("Parameter 'robot_ip' not set");
  }
  RCLCPP_INFO(this->get_logger(), "Franka gripper IP: %s", robot_ip.c_str());

  this->default_speed_ = std::make_shared<double>(
      this->get_parameter("default_speed").as_double());
  this->default_epsilon_inner_ = std::make_shared<double>(
      this->get_parameter("default_grasp_epsilon.inner").as_double());
  this->default_epsilon_outer_ = std::make_shared<double>(
      this->get_parameter("default_grasp_epsilon.outer").as_double());

  if (std::vector<std::string> joint_names;
      !this->get_parameter("gripper_joint_names", joint_names)) {
    RCLCPP_WARN(this->get_logger(), "Parameter 'gripper_joint_names' not set");
    this->gripper_joint_names_ = std::make_shared<std::vector<std::string>>();
  } else {
    this->gripper_joint_names_ =
        std::make_shared<std::vector<std::string>>(joint_names);
  }

  if (this->gripper_joint_names_->size() != 2) {
    RCLCPP_FATAL(this->get_logger(),
                 "Parameter 'gripper_joint_names' needs exactly two arguments, "
                 "got %ld instead",
                 this->gripper_joint_names_->size());
    throw std::invalid_argument(
        "Parameter 'gripper_joint_names' has wrong number of arguments");
  }

  const double kStatePublishRate =
      static_cast<double>(this->get_parameter("state_publish_rate").as_int());

  const double kFeedbackPublishRate =
      static_cast<double>(this->get_parameter("feedback_publish_rate").as_int());

  this->future_wait_timeout_ = std::make_shared<std::chrono::nanoseconds>(
      rclcpp::WallRate(kFeedbackPublishRate).period());

  try {
    this->gripper_ = std::make_unique<franka::Gripper>(robot_ip);
  } catch (const franka::Exception& exception) {
    RCLCPP_FATAL(this->get_logger(), "%s", exception.what());
    throw;
  }
  RCLCPP_INFO(this->get_logger(), "🔗 Connected to gripper");

  current_gripper_state_ =
      std::make_shared<franka::GripperState>(gripper_->readOnce());

  this->stop_service_ = create_service<Trigger>(
      "~/stop",
      [this](std::shared_ptr<Trigger::Request> /*request*/,
             std::shared_ptr<Trigger::Response> response) {
        return stopServiceCallback(std::move(response));
      });

  // Homing action server
  constexpr auto kHomingTask = Task::kHoming;
  this->homing_server_ = rclcpp_action::create_server<Homing>(
      this, "~/homing",
      [this, kHomingTask](auto /*uuid*/, auto /*goal*/) {
        return handleGoal(kHomingTask);
      },
      [this, kHomingTask](const auto& /*goal_handle*/) {
        return handleCancel(kHomingTask);
      },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { executeHoming(goal_handle); }}.detach();
      });

  // Move action server
  constexpr auto kMoveTask = Task::kMove;
  this->move_server_ = rclcpp_action::create_server<Move>(
      this, "~/move",
      [this, kMoveTask](auto /*uuid*/, auto /*goal*/) {
        return handleGoal(kMoveTask);
      },
      [this, kMoveTask](const auto& /*goal_handle*/) {
        return handleCancel(kMoveTask);
      },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { executeMove(goal_handle); }}.detach();
      });

  // Grasp action server - 使用新的抢占逻辑
  this->grasp_server_ = rclcpp_action::create_server<Grasp>(
      this, "~/grasp",
      // handle_goal callback
      [this](const rclcpp_action::GoalUUID& /*uuid*/,
             std::shared_ptr<const Grasp::Goal> /*goal*/) {
        RCLCPP_INFO(this->get_logger(), "Received Grasping request");

        // 请求取消当前正在执行的 goal
        {
          std::lock_guard<std::mutex> lock(current_goal_mutex_);
          if (current_grasp_goal_handle_ != nullptr) {
            RCLCPP_INFO(this->get_logger(), "🔄 Preempting current grasp goal");
            cancel_current_grasp_ = true;
            // 尝试停止 gripper
            try {
              gripper_->stop();
            } catch (const franka::Exception& e) {
              RCLCPP_WARN(this->get_logger(), "Failed to stop gripper: %s", e.what());
            }
          }
        }

        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      // handle_cancel callback
      [this](const std::shared_ptr<GoalHandleGrasp>& /*goal_handle*/) {
        RCLCPP_INFO(this->get_logger(), "Received cancel request for Grasping");
        cancel_current_grasp_ = true;
        try {
          gripper_->stop();
        } catch (const franka::Exception& e) {
          RCLCPP_WARN(this->get_logger(), "Failed to stop gripper: %s", e.what());
        }
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      // handle_accepted callback
      [this](const std::shared_ptr<GoalHandleGrasp>& goal_handle) {
        std::thread{[goal_handle, this]() { executeGrasp(goal_handle); }}.detach();
      });

  // GripperCommand action server
  constexpr auto kGripperCommandTask = Task::kGripperCommand;
  this->gripper_command_server_ = rclcpp_action::create_server<GripperCommand>(
      this, "~/gripper_action",
      [this, kGripperCommandTask](auto /*uuid*/, auto /*goal*/) {
        return handleGoal(kGripperCommandTask);
      },
      [this, kGripperCommandTask](const auto& /*goal_handle*/) {
        return handleCancel(kGripperCommandTask);
      },
      [this](const auto& goal_handle) {
        return std::thread{[goal_handle, this]() { onExecuteGripperCommand(goal_handle); }}.detach();
      });

  this->joint_states_publisher_ =
      this->create_publisher<JointState>("~/joint_states", 1);

  this->state_publisher_ = this->create_publisher<Bool>("~/state", 10);

  this->timer_ = this->create_wall_timer(
      rclcpp::WallRate(kStatePublishRate).period(),
      [this]() { return publishGripperState(); });

  // Homing at startup
  try {
    RCLCPP_INFO(this->get_logger(), "🏠 Performing gripper homing...");
    gripper_->homing();
    RCLCPP_INFO(this->get_logger(), "✅ Gripper homing completed");

    *current_gripper_state_ = gripper_->readOnce();
    RCLCPP_INFO(this->get_logger(), "📏 Gripper max_width: %f, current width: %f",
                current_gripper_state_->max_width,
                current_gripper_state_->width);
  } catch (const franka::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "Homing failed: %s", e.what());
    throw;
  }
}

rclcpp_action::GoalResponse FrankaGripperInterface::handleGoal(const Task task) {
  RCLCPP_INFO(this->get_logger(), "Received %s request", getTaskName(task).c_str());
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse FrankaGripperInterface::handleCancel(const Task task) const {
  RCLCPP_INFO(this->get_logger(), "Received request to cancel %s", getTaskName(task).c_str());
  return rclcpp_action::CancelResponse::ACCEPT;
}


void FrankaGripperInterface::executeHoming(
    const std::shared_ptr<GoalHandleHoming>& goal_handle) {
  const auto kCommand = [this]() { return gripper_->homing(); };
  executeCommand(goal_handle, Task::kHoming, kCommand);
}

void FrankaGripperInterface::executeMove(
    const std::shared_ptr<GoalHandleMove>& goal_handle) {
  auto command = [goal_handle, this]() {
    const auto kGoal = goal_handle->get_goal();
    return gripper_->move(kGoal->width, kGoal->speed);
  };
  executeCommand(goal_handle, Task::kMove, command);
}

void FrankaGripperInterface::executeGrasp(
    const std::shared_ptr<GoalHandleGrasp>& goal_handle) {

  // 等待获取执行锁（确保同一时间只有一个 grasp 在执行）
  std::unique_lock<std::mutex> exec_lock(grasp_execution_mutex_);

  // 注册当前 goal handle
  {
    std::lock_guard<std::mutex> lock(current_goal_mutex_);
    current_grasp_goal_handle_ = goal_handle;
    cancel_current_grasp_ = false;
  }

  const auto kGoal = goal_handle->get_goal();

  // 读取当前夹爪宽度
  double current_width;
  {
    std::lock_guard<std::mutex> lock(gripper_state_mutex_);
    current_width = current_gripper_state_->width;
  }

  // 判断是抓取还是松开
  const bool is_closing = (kGoal->width < current_width);

  // 发布状态
  Bool msg;
  msg.data = is_closing;
  state_publisher_->publish(msg);

  const auto result = std::make_shared<franka_msgs::action::Grasp::Result>();

  // 检查是否在执行前就被取消
  if (goal_handle->is_canceling()) {
    RCLCPP_WARN(get_logger(), "🟡 Gripper action canceled before execution");
    result->success = false;
    {
      std::lock_guard<std::mutex> lock(current_goal_mutex_);
      current_grasp_goal_handle_ = nullptr;
    }
    goal_handle->canceled(result);
    return;
  }

  // 如果被抢占（cancel_current_grasp_ 为 true 但 goal_handle 不是 canceling 状态）
  // 这意味着有新的 goal 进来了，我们应该 abort 当前的
  if (cancel_current_grasp_.load()) {
    RCLCPP_WARN(get_logger(), "🟡 Gripper action preempted by new goal");
    result->success = false;
    {
      std::lock_guard<std::mutex> lock(current_goal_mutex_);
      current_grasp_goal_handle_ = nullptr;
    }
    goal_handle->abort(result);
    return;
  }

  // 根据方向选择不同的操作
  try {
    if (is_closing) {
      // 抓取：使用力控 grasp
      RCLCPP_INFO(get_logger(), "🔵 Gripper GRASPING with force control...");
      RCLCPP_INFO(get_logger(), "🔧 width=%.4f, speed=%.2f, force=%.1f, epsilon=[%.3f, %.3f]",
                  kGoal->width, kGoal->speed, kGoal->force,
                  kGoal->epsilon.inner, kGoal->epsilon.outer);

      result->success = gripper_->grasp(
          kGoal->width,
          kGoal->speed > 0 ? kGoal->speed : *default_speed_,
          kGoal->force,
          kGoal->epsilon.inner > 0 ? kGoal->epsilon.inner : *default_epsilon_inner_,
          kGoal->epsilon.outer > 0 ? kGoal->epsilon.outer : *default_epsilon_outer_);
    } else {
      // 松开：使用 move
      RCLCPP_INFO(get_logger(), "🔵 Gripper MOVING (release)...");
      RCLCPP_INFO(get_logger(), "🔧 width=%.4f, speed=%.2f",
                  kGoal->width, kGoal->speed);

      result->success = gripper_->move(
          kGoal->width,
          kGoal->speed > 0 ? kGoal->speed : *default_speed_);
    }
  } catch (const franka::Exception& e) {
    RCLCPP_ERROR(get_logger(), "Gripper action failed: %s", e.what());
    result->success = false;
  }

  // 清除当前 goal handle
  {
    std::lock_guard<std::mutex> lock(current_goal_mutex_);
    current_grasp_goal_handle_ = nullptr;
  }

  // 检查执行后的状态
  // 注意：只有当 goal_handle->is_canceling() 为 true 时才能调用 canceled()
  if (goal_handle->is_canceling()) {
    RCLCPP_WARN(get_logger(), "🟡 Gripper action canceled");
    goal_handle->canceled(result);
    return;
  }

  // 如果被抢占（通过 cancel_current_grasp_ 标志）
  if (cancel_current_grasp_.load()) {
    RCLCPP_WARN(get_logger(), "🟡 Gripper action preempted");
    result->success = false;
    goal_handle->abort(result);
    return;
  }

  if (result->success) {
    RCLCPP_INFO(get_logger(), "🟢 Gripper action succeeded");
    goal_handle->succeed(result);
  } else {
    // grasp 返回 false 通常表示物体被夹住了（没有完全闭合到目标宽度）
    // 这在实际抓取场景中是正常的
    if (is_closing) {
      RCLCPP_INFO(get_logger(), "🟢 Gripper grasp completed (object likely grasped)");
      goal_handle->succeed(result);  // 抓取场景下，这通常算成功
    } else {
      RCLCPP_WARN(get_logger(), "🔴 Gripper move failed");
      goal_handle->abort(result);
    }
  }
}

void FrankaGripperInterface::onExecuteGripperCommand(
    const std::shared_ptr<GoalHandleGripperCommand>& goal_handle) {
  const auto kGoal = goal_handle->get_goal();
  const double kTargetWidth = 2 * kGoal->command.position;

  std::unique_lock<std::mutex> guard(gripper_state_mutex_);
  const auto result = std::make_shared<control_msgs::action::GripperCommand::Result>();
  const double kCurrentWidth = current_gripper_state_->width;

  if (kTargetWidth > current_gripper_state_->max_width || kTargetWidth < 0) {
    RCLCPP_ERROR(this->get_logger(),
                 "GripperServer: Commanding out of range width! max_width = %f command = %f",
                 current_gripper_state_->max_width, kTargetWidth);
    goal_handle->abort(result);
    return;
  }

  if (constexpr double kSamePositionThreshold = 1e-4;
      std::abs(kTargetWidth - kCurrentWidth) < kSamePositionThreshold) {
    result->effort = 0;
    result->position = kCurrentWidth;
    result->reached_goal = true;
    result->stalled = false;
    goal_handle->succeed(result);
    return;
  }
  guard.unlock();

  auto command = [kTargetWidth, kCurrentWidth, kGoal, this]() {
    if (kTargetWidth >= kCurrentWidth) {
      return gripper_->move(kTargetWidth, *default_speed_);
    }
    return gripper_->grasp(kTargetWidth, *default_speed_,
                           kGoal->command.max_effort, *default_epsilon_inner_,
                           *default_epsilon_outer_);
  };

  executeGripperCommand(goal_handle, command);
}

void FrankaGripperInterface::executeGripperCommand(
    const std::shared_ptr<GoalHandleGripperCommand>& goal_handle,
    const std::function<bool()>& command_handler) {
  const auto kTaskName = getTaskName(Task::kGripperCommand);
  RCLCPP_INFO(this->get_logger(), "Gripper %s...", kTaskName.c_str());

  auto command_execution_thread = [command_handler, this]() {
    auto result = std::make_shared<GripperCommand::Result>();
    try {
      result->reached_goal = command_handler();
    } catch (const franka::Exception& e) {
      result->reached_goal = false;
      RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    }
    return result;
  };

  std::future<std::shared_ptr<typename GripperCommand::Result>> result_future =
      std::async(std::launch::async, command_execution_thread);

  while (!resultIsReady(result_future, *future_wait_timeout_) && rclcpp::ok()) {
    if (goal_handle->is_canceling()) {
      gripper_->stop();
      const auto result = result_future.get();
      RCLCPP_WARN(get_logger(), "Gripper %s canceled", kTaskName.c_str());
      goal_handle->canceled(result);
      return;
    }
    publishGripperCommandFeedback(goal_handle);
  }

  if (rclcpp::ok()) {
    const auto kResult = result_future.get();
    std::lock_guard<std::mutex> guard(gripper_state_mutex_);
    kResult->position = current_gripper_state_->width;
    kResult->effort = 0.;
    if (kResult->reached_goal) {
      RCLCPP_INFO(get_logger(), "Gripper %s succeeded", kTaskName.c_str());
      goal_handle->succeed(kResult);
    } else {
      RCLCPP_WARN(get_logger(), "Gripper %s failed", kTaskName.c_str());
      goal_handle->abort(kResult);
    }
  }
}

void FrankaGripperInterface::stopServiceCallback(
    const std::shared_ptr<Trigger::Response>& response) {
  RCLCPP_INFO(this->get_logger(), "Stopping gripper ...");
  const auto action_result =
      withResultGenerator<Homing>([this]() { return gripper_->stop(); })();
  response->success = action_result->success;
  response->message = action_result->error;
  if (response->success) {
    RCLCPP_INFO(this->get_logger(), "Gripper stopped");
  } else {
    RCLCPP_WARN(this->get_logger(), "Gripper could not be stopped");
  }
  if (!response->message.empty()) {
    RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
  }
}

void FrankaGripperInterface::publishGripperState() {
  std::lock_guard<std::mutex> lock(gripper_state_mutex_);
  try {
    *current_gripper_state_ = gripper_->readOnce();
  } catch (const franka::Exception& e) {
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
  }
  sensor_msgs::msg::JointState joint_states;
  joint_states.header.stamp = this->now();
  joint_states.name.push_back(this->gripper_joint_names_->at(0));
  joint_states.name.push_back(this->gripper_joint_names_->at(1));
  joint_states.position.push_back(current_gripper_state_->width / 2);
  joint_states.position.push_back(current_gripper_state_->width / 2);
  joint_states.velocity.push_back(0.0);
  joint_states.velocity.push_back(0.0);
  joint_states.effort.push_back(0.0);
  joint_states.effort.push_back(0.0);
  joint_states_publisher_->publish(joint_states);
}

void FrankaGripperInterface::publishGripperCommandFeedback(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<GripperCommand>>& goal_handle) {
  const auto gripper_feedback = std::make_shared<GripperCommand::Feedback>();
  std::lock_guard<std::mutex> guard(gripper_state_mutex_);
  gripper_feedback->position = current_gripper_state_->width;
  gripper_feedback->effort = 0.;
  goal_handle->publish_feedback(gripper_feedback);
}

}  // namespace minder1_franka_interface
