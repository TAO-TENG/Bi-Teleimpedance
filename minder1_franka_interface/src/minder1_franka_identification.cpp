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

class CalibrationExecutor : public rclcpp::Node {
public:
  CalibrationExecutor() : Node("multi_goal_executor") {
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

    left_arm_done_ = std::make_shared<bool>(false);
    right_arm_done_ = std::make_shared<bool>(false);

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

  void spin() { rclcpp::spin(this->get_node_base_interface()); }

private:
  rclcpp_action::Client<EJP>::SharedPtr left_arm_client_ptr_;
  rclcpp_action::Client<EJP>::SharedPtr right_arm_client_ptr_;

  std::shared_ptr<bool> left_arm_done_;
  std::shared_ptr<bool> right_arm_done_;

  std::shared_ptr<bool> continue_;

  void checkContinue() const {
    while (rclcpp::ok()) {
      if (*continue_) {
        *continue_ = false;
        break;
      }
      std::this_thread::sleep_for(
          std::chrono::milliseconds(10)); // Sleep to avoid busy-waiting
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto identification_helper = std::make_shared<CalibrationExecutor>();

  // auto spin_thread = std::thread(&IdentificationHelper::spin,
  //                                identification_helper);
  std::thread spin_thread(
      [identification_helper] { rclcpp::spin(identification_helper); });

  auto check_thread = std::thread(&CalibrationExecutor::waitForArmSuccess,
                                  identification_helper);

  static constexpr std::array kQMax{2.7437, 1.7837, 2.9007, -0.1518,
                                    2.8065, 4.5169, 3.0159};
  static constexpr std::array kQMin{-2.7437, -1.7837, -2.9007, -3.0421,
                                    -2.8065, 0.5445,  -3.0159};

  auto cleanup = [&] {
    check_thread.join();
    spin_thread.join();
    rclcpp::shutdown();
    return 0;
  };

  // Home all
  // {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}
  EJP::Goal left_arm_goal;
  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  EJP::Goal right_arm_goal;
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  // Joint 7 -2.5 ~ 2.5
  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, -2.5}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, -2.5}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, 2.5}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, 2.5}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  // Joint 6 1~4
  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -3 * M_PI_4, 0, 1, M_PI_4},
                                     left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -3 * M_PI_4, 0, 1, M_PI_4},
                                     right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -3 * M_PI_4, 0, 4, M_PI_4},
                                     left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -3 * M_PI_4, 0, 4, M_PI_4},
                                     right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  // Joint 5 -2~2
  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, 2, M_PI_2, M_PI_4}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, 2, M_PI_2, M_PI_4}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, -2, M_PI_2, M_PI_4}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0, -3 * M_PI_4, -2, M_PI_2, M_PI_4}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  if (!identification_helper->sendArmGoal(left_arm_goal, right_arm_goal)) {
    cleanup();
  }

  // Joint 4 -2.5~-1
  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -1, 0, M_PI_2, M_PI_4},
                                     left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -1, 0, M_PI_2, M_PI_4},
                                     right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -2.5, 0, M_PI_2, M_PI_4},
                                     left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                     {0, -M_PI_4, 0, -2.5, 0, M_PI_2, M_PI_4},
                                     right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  // Joint 3 -1~1
  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0.8, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, 0.8, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, -0.8, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0, -M_PI_4, -0.8, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  // Joint 2 -1~0
  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                     {0, 0, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4},
                                     left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                     {0, 0, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4},
                                     right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                     {0, -1, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4},
                                     left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                     {0, -1, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4},
                                     right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  // Joint 1 -1~1
  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {0.5, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {0.5, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal(
      "left_arm", EJP::Goal::ABSOLUTE,
      {-0.5, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, left_arm_goal);
  CalibrationExecutor::buildArmGoal(
      "right_arm", EJP::Goal::ABSOLUTE,
      {-0.5, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, left_arm_goal);
  CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::HOME,
                                     {0, 0, 0, 0, 0, 0, 0}, right_arm_goal);
  identification_helper->sendArmGoal(left_arm_goal, right_arm_goal);

  cleanup();
  return 0;
}
