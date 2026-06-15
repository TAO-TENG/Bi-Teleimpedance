// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sys/wait.h>
#include <thread>

#include <std_msgs/msg/int8.hpp>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>

#include <minder1_franka_interface/sdl2_interface.hpp>
#include <minder1_franka_interface/utils.hpp>

#include <std_msgs/msg/bool.hpp>

using namespace minder1_franka_interface;

using Int8 = std_msgs::msg::Int8;
using Grasp = franka_msgs::action::Grasp;
using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

using Move = franka_msgs::action::Move;
using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;

class GripperHelper final : public rclcpp::Node {

  static constexpr double kDefaultGraspForce = 30; // N
  static constexpr double kDefaultSpeed = 0.5;     // m/s

public:
  GripperHelper() : Node("minder1_gripper_helper") {
    rate_ = std::make_shared<rclcpp::Rate>(100);
    sdl_interface_ = std::make_shared<SDL2Interface>();

    topics_to_record_ = std::make_shared<std::vector<std::string>>();
    this->declare_parameter("topics_to_record", std::vector<std::string>{});
    this->get_parameter("topics_to_record", *topics_to_record_);

    if (topics_to_record_->empty()) {
      throw std::runtime_error("topics_to_record is empty");
    }

    RCLCPP_INFO(this->get_logger(), "🎬 Topics to record:");
    logArrayLike(this->get_logger(), *topics_to_record_);

    is_recording_activated_ = std::make_shared<bool>(false);

    local_key_frame_id_ = std::make_shared<int>(0);

    is_left_hand_grasping_ = std::make_shared<bool>(false);
    is_right_hand_grasping_ = std::make_shared<bool>(false);

    is_in_active_mode_ = std::make_shared<bool>(false);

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

    active_mode_publisher_ = this->create_publisher<std_msgs::msg::Bool>("/active_mode", 10);

    key_frame_publisher_ = this->create_publisher<Int8>("/key_frame", 10);

    left_hand_done_ = std::make_shared<bool>(false);
    right_hand_done_ = std::make_shared<bool>(false);

    left_can_take_cmds_ = std::make_shared<bool>(true);
    right_can_take_cmds_ = std::make_shared<bool>(true);
  }

  void startSDL2() const { sdl_interface_->start(); }

  bool startBagRecording(pid_t &pid) const {
    pid = fork();
    if (pid < 0) {
      return false;
    }

    if (pid == 0) {
      // Convert std::vector<std::string> to char* array
      std::vector<const char *> args;
      args.push_back("ros2");
      args.push_back("bag");
      args.push_back("record");
      for (const auto &topic : *topics_to_record_) {
        args.push_back(topic.c_str());
      }
      // Add this topic by default
      args.push_back("/key_frame");
      args.push_back(nullptr);

      // Execute ros2 bag record command
      execvp("ros2", const_cast<char *const *>(args.data()));
      return false;
    }
    return true;
  }

  void stopBagRecording(const pid_t &pid) const {
    if (kill(pid, SIGTERM) == 0) {
      RCLCPP_INFO(this->get_logger(),
                  "Successfully terminated the ROS 2 bag process");
    } else {
      RCLCPP_ERROR(this->get_logger(),
                   "Failed to terminate the ROS 2 bag process");
    }

    int status;
    waitpid(pid, &status, 0);
  }

  void startMonitoringRecordStatus() const {
    pid_t pid;
    int record_count = 0;
    while (rclcpp::ok()) {
      if (sdl_interface_->isRecordingActivated()) {
        if (!*is_recording_activated_) {
          *is_recording_activated_ = startBagRecording(pid);
        }
      } else {
        if (*is_recording_activated_) {
          stopBagRecording(pid);
          record_count++;
          RCLCPP_WARN_STREAM(this->get_logger(),
                             "Record count: " << record_count);
          *is_recording_activated_ = false;
        }
      }

      if (const auto remote_id = sdl_interface_->getKeyframeID();
          remote_id > 0) {
        if (*local_key_frame_id_ != remote_id) {
          *local_key_frame_id_ = remote_id;
          Int8 msg;
          msg.data = *local_key_frame_id_;
          key_frame_publisher_->publish(msg);
          RCLCPP_WARN_STREAM(this->get_logger(),
                             "Published key frame: " << remote_id);
        }
      } else {
        if (*local_key_frame_id_ != 0) {
          *local_key_frame_id_ = 0;
        }
      }
    }
  }

  void startLeftHandControlLoop() const {
    while (rclcpp::ok()) {
      std::this_thread::sleep_for(
          std::chrono::milliseconds(10)); // Sleep to avoid busy-waiting

      if (!*left_can_take_cmds_) {
        continue;
      }

      if (sdl_interface_->isLeftActive() && !*is_left_hand_grasping_) {
        // Left hand grasp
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
        sendHandGraspGoal(0.03, kDefaultSpeed, 1, true);
      }
    }
  }

  void startRightHandControlLoop() const {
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
        sendHandGraspGoal(0.03, kDefaultSpeed, 1, false);
      }
    }
  }

  void sendHandGraspGoal(const double &width, const double &speed,
                         const double &force, const bool &is_left) const {
    Grasp::Goal grasp_msg;
    grasp_msg.width = width;
    grasp_msg.speed = speed;
    grasp_msg.force = force;
    grasp_msg.epsilon.inner = 0.03;
    grasp_msg.epsilon.outer = 0.03;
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
      checkLeftHandAvailable();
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
      checkRightHandAvailable();
      sdl_interface_->resumeRight();
    }
  }

  void leftHandMoveResultCb(const GoalHandleMove::WrappedResult &result) const {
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

  void
  rightHandMoveResultCb(const GoalHandleMove::WrappedResult &result) const {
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

  void startActiveModeServiceLoop() const{
      while(rclcpp::ok()){
          rate_->sleep();
          if(sdl_interface_->isActiveControlActivated() && !*is_in_active_mode_){
              *is_in_active_mode_ = !*is_in_active_mode_;
              auto active_mode_msg = std_msgs::msg::Bool();
              active_mode_msg.data = true;
              active_mode_publisher_->publish(active_mode_msg);
          }
          else if(!sdl_interface_->isActiveControlActivated() && *is_in_active_mode_){
              *is_in_active_mode_ = !*is_in_active_mode_;
              auto active_mode_msg = std_msgs::msg::Bool();
              active_mode_msg.data = false;
              active_mode_publisher_->publish(active_mode_msg);
          }
      }
  }

private:
  std::shared_ptr<rclcpp::Rate> rate_;
  std::shared_ptr<SDL2Interface> sdl_interface_;

  rclcpp_action::Client<Move>::SharedPtr left_hand_move_client_ptr_;
  rclcpp_action::Client<Move>::SharedPtr right_hand_move_client_ptr_;

  rclcpp_action::Client<Grasp>::SharedPtr left_hand_grasp_client_ptr_;
  rclcpp_action::Client<Grasp>::SharedPtr right_hand_grasp_client_ptr_;

  std::shared_ptr<std::vector<std::string>> topics_to_record_;
  std::shared_ptr<bool> is_recording_activated_;

  std::shared_ptr<int> local_key_frame_id_;
  rclcpp::Publisher<Int8>::SharedPtr key_frame_publisher_;

  std::shared_ptr<bool> is_left_hand_grasping_;
  std::shared_ptr<bool> is_right_hand_grasping_;

  std::shared_ptr<bool> left_hand_done_;
  std::shared_ptr<bool> right_hand_done_;

  std::shared_ptr<bool> left_can_take_cmds_;
  std::shared_ptr<bool> right_can_take_cmds_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr active_mode_publisher_;

  std::shared_ptr<bool> is_in_active_mode_;

  void checkLeftHandAvailable() const {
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

  void checkRightHandAvailable() const {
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
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  rclcpp::executors::MultiThreadedExecutor executor;
  const auto gripper_helper = std::make_shared<GripperHelper>();

  auto sdl2_start = std::thread(&GripperHelper::startSDL2, gripper_helper);
  auto monitor_start =
      std::thread(&GripperHelper::startMonitoringRecordStatus, gripper_helper);
  auto left_start =
      std::thread(&GripperHelper::startLeftHandControlLoop, gripper_helper);
  auto right_start =
      std::thread(&GripperHelper::startRightHandControlLoop, gripper_helper);
  auto active_mode_start =
      std::thread(&GripperHelper::startActiveModeServiceLoop, gripper_helper);

  executor.add_node(gripper_helper);
  executor.spin();

  sdl2_start.join();
  monitor_start.join();
  left_start.join();
  right_start.join();
  active_mode_start.join();

  rclcpp::shutdown();
  return 0;
}