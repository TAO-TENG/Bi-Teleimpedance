// Copyright (c) 2024. SOTA Robotics (HK) Limited.
//Code for 6-D force/torque sensor identification
/***
 * Start the identification script with <arm_id> (left_arm/right_arm/bimanual_arms)
 * and <wrench_sensor_ip> <wrench_sensor_ip_1>
***/
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <fstream>
#include <iostream>
#include <yaml-cpp/yaml.h>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/homing.hpp>
#include <franka_msgs/action/move.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <minder1_msgs/action/execute_joint_positions.hpp>

#include "minder1_franka_interface/sri_interface.hpp"
#include "minder1_franka_interface/utils.hpp"
#include <chrono>

using namespace std::chrono_literals;
using namespace std::placeholders;
using namespace minder1_franka_interface;

using EJP = minder1_msgs::action::ExecuteJointPositions;
using GoalHandleEJP = rclcpp_action::ClientGoalHandle<EJP>;

using Homing = franka_msgs::action::Homing;
using GoalHandleHoming = rclcpp_action::ClientGoalHandle<Homing>;

using Grasp = franka_msgs::action::Grasp;
using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;

using Move = franka_msgs::action::Move;
using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;

using PoseStamped = geometry_msgs::msg::PoseStamped;

// // original
// constexpr std::array<double, 16> m_ee_to_f_leader_arm_array =
//   {-0.707107,-0.707107,0,0,0.707107,-0.707107,0,0,0,0,1,0,0,0,0.0265,1};
// the same to the follower arm
constexpr std::array<double, 16> m_ee_to_f_leader_arm_array =
{0.707107,-0.707107,0,0,0.707107,0.707107,0,0,0,0,1,0,0,0,0.15,1};

// 90 degree flange
// constexpr std::array<double, 16> m_ee_to_f_follower_arm_array =
//   {6.12323e-17,0,-1,0,0.707107,0.707107,4.32978e-17,0,0.707107,-0.707107,4.32978e-17,0,0.101,-0.101,0.0787,1};
// Without 90 degree flange
constexpr std::array<double, 16> m_ee_to_f_follower_arm_array =
{0.707107,0.707107,0,0,-0.707107,0.707107,0,0,0,0,1,0,0,0,0.15,1};

namespace ft_sensor_identification {

// Function to find out if the frame to which the pose topics corresponds is the kFlange or EndEffector.
void find_out_pose_attached_frame(bool &is_kFlange) {
  std::string user_input;
  std::cout << "Dose the pose topic correspond to kFlange frame? (y/n or yes/no): ";
  std::cin >> user_input;

  // Convert user input to lowercase
  for (auto& c : user_input) {
    c = std::tolower(c);
  }

  if (user_input == "y" || user_input == "yes") {
    is_kFlange = true;
  } else if (user_input == "n" || user_input == "no") {
    is_kFlange = false;
  } else {
    std::cerr << "Invalid input. Please enter 'y'/'yes' or 'n'/'no'." << std::endl;
  }
}

// Function to find out if the arm to which the sensor is attached is the leader or follower arm.
void find_out_arm_type(bool &is_leader_arm) {
    std::string user_input;
    std::cout << "Is this the leader arm? (y/n or yes/no): ";
    std::cin >> user_input;

    // Convert user input to lowercase
    for (auto& c : user_input) {
      c = std::tolower(c);
    }

    if (user_input == "y" || user_input == "yes") {
      is_leader_arm = true;
    } else if (user_input == "n" || user_input == "no") {
      is_leader_arm = false;
    } else {
      std::cerr << "Invalid input. Please enter 'y'/'yes' or 'n'/'no'." << std::endl;
    }
}

class FTSensorHelper {
public:
  FTSensorHelper() = default;

  [[nodiscard]] Eigen::VectorXd getCalibrationParams() const {
    Eigen::VectorXd ft_calibration_params(10);

    ft_calibration_params =
        H_.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV).solve(Z_);

    return ft_calibration_params;
  }

  void addMeasurement(const Eigen::VectorXd &measurement,
                      const Eigen::Vector3d &gravity) {
    num_measurements_++;

    Eigen::MatrixXd h = getMeasurementMatrix(gravity);
    Eigen::VectorXd z = Eigen::Matrix<double, 6, 1>::Zero();
    z(0) = measurement(0);
    z(1) = measurement(1);
    z(2) = measurement(2);
    z(3) = measurement(3);
    z(4) = measurement(4);
    z(5) = measurement(5);

    if (num_measurements_ == 1) {
      H_ = h;
      Z_ = z;
    } else {
      const Eigen::MatrixXd H_temp = H_;
      const Eigen::VectorXd Z_temp = Z_;

      H_.resize(num_measurements_ * 6, 10);
      Z_.resize(num_measurements_ * 6);

      H_.topRows((num_measurements_ - 1) * 6) = H_temp;
      Z_.topRows((num_measurements_ - 1) * 6) = Z_temp;

      H_.bottomRows(6) = h;
      Z_.bottomRows(6) = z;
    }
  }

private:
  Eigen::MatrixXd H_; // stacked measurement matrices
  Eigen::VectorXd Z_; // stacked F/T measurements

  unsigned int num_measurements_{0}; // number of stacked measurements;

  static Eigen::MatrixXd getMeasurementMatrix(const Eigen::Vector3d &g) {
    Eigen::Vector3d w = Eigen::Vector3d::Zero();
    Eigen::Vector3d alpha = Eigen::Vector3d::Zero();
    Eigen::Vector3d a = Eigen::Vector3d::Zero();

    Eigen::MatrixXd H = Eigen::Matrix<double, 6, 10>::Zero();

    for (unsigned int i = 0; i < 3; i++) {
      for (unsigned int j = 4; j < 10; j++) {
        if (i == j - 4) {
          H(i, j) = 1.0;
        } else {
          H(i, j) = 0.0;
        }
      }
    }

    for (unsigned int i = 3; i < 6; i++) {
      H(i, 0) = 0.0;
    }

    H(3, 1) = 0.0;
    H(4, 2) = 0.0;
    H(5, 3) = 0.0;

    for (unsigned int i = 0; i < 3; i++) {
      H(i, 0) = a(i) - g(i);
    }

    H(0, 1) = -w(1) * w(1) - w(2) * w(2);
    H(0, 2) = w(0) * w(1) - alpha(2);
    H(0, 3) = w(0) * w(2) + alpha(1);

    H(1, 1) = w(0) * w(1) + alpha(2);
    H(1, 2) = -w(0) * w(0) - w(2) * w(2);
    H(1, 3) = w(1) * w(2) - alpha(0);

    H(2, 1) = w(0) * w(2) - alpha(1);
    H(2, 2) = w(1) * w(2) + alpha(0);
    H(2, 3) = -w(1) * w(1) - w(0) * w(0);

    H(3, 2) = a(2) - g(2);
    H(3, 3) = -a(1) + g(1);

    H(4, 1) = -a(2) + g(2);
    H(4, 3) = a(0) - g(0);

    H(5, 1) = a(1) - g(1);
    H(5, 2) = -a(0) + g(0);

    for (unsigned int i = 3; i < 6; i++) {
      for (unsigned int j = 4; j < 10; j++) {
        if (i == (j - 4)) {
          H(i, j) = 1.0;
        } else {
          H(i, j) = 0.0;
        }
      }
    }

    return H;
  }
};
///////////////////////////////////////////////////////////////////////////////////////
class FTSensorCalibrator {
public:
  explicit FTSensorCalibrator(const rclcpp::Logger &logger) : logger_(logger) {
    helper_ = std::make_shared<FTSensorHelper>();
  }

  void addMeasurement(const Eigen::VectorXd &mean,
                      const Eigen::Vector3d &gravity) const {
    helper_->addMeasurement(-mean, gravity);
    // saveMeasurements(gravity_ft_frame, ft_avg_);
  }

  void getCalibration(double &mass, Eigen::Vector3d &COM_position,
                      Eigen::Vector3d &f_bias, Eigen::Vector3d &t_bias) {

    Eigen::VectorXd ft_calib = helper_->getCalibrationParams();

    mass = ft_calib(0);
    if (mass <= 0.0) {
      RCLCPP_ERROR(logger_, "Error in estimated mass (<= 0)");
      return;
    }

    Eigen::Vector3d com(ft_calib(1) / mass, ft_calib(2) / mass,
                        ft_calib(3) / mass);

    COM_position = com;

    f_bias(0) = -ft_calib(4);
    f_bias(1) = -ft_calib(5);
    f_bias(2) = -ft_calib(6);
    t_bias(0) = -ft_calib(7);
    t_bias(1) = -ft_calib(8);
    t_bias(2) = -ft_calib(9);
  }

private:
  rclcpp::Logger logger_;

  std::shared_ptr<FTSensorHelper> helper_;
};
///////////////////////////////////////////////////////////////////////////////////////
class CalibrationExecutor final : public rclcpp::Node {
  const int kN = 500;

public:
  CalibrationExecutor(const std::string &arm_id,
                      const bool &is_kFlange,
                      const bool &is_leader_arm,
                      const std::string &wrench_sensor_ip,
                      const std::string &wrench_sensor_ip_1 = "") : Node("calibration_executor") {
    freq_ = 200;
    window_size_ = 10;
    is_kFlange_ = std::make_shared<bool>();
    *is_kFlange_ = is_kFlange;
    is_leader_arm_ = std::make_shared<bool>();
    *is_leader_arm_ = is_leader_arm;
    if (arm_id == "left_arm" || arm_id == "bimanual_arms") {
      assert(wrench_sensor_ip != "");
      if (*is_leader_arm_) {
        left_sri_interface_ = std::make_shared<SRIInterface>(
                              wrench_sensor_ip,
                              this->get_logger(),
                         0,
                         Eigen::Vector3d::Zero(),
                         Eigen::VectorXd::Zero(kChannels),
             Eigen::Vector3d(0.0, 0.0, 0.0265),
          -3 * M_PI / 4.0,
                               static_cast<size_t>(freq_),
                               window_size_);
        RCLCPP_INFO(this->get_logger(), "Left leader arm SRI interface initialized");
      }
      else {
        left_sri_interface_ = std::make_shared<SRIInterface>(
                             wrench_sensor_ip,
                             this->get_logger(),
                        0,
                        Eigen::Vector3d::Zero(),
                        Eigen::VectorXd::Zero(kChannels),
            Eigen::Vector3d(0.0, 0.0, 0.0387),
         0.0,
                             static_cast<size_t>(freq_),
                             window_size_);
        RCLCPP_INFO(this->get_logger(), "Left follower arm SRI interface initialized");
      }
    }
    if (arm_id == "right_arm" || arm_id == "bimanual_arms") {
      if (arm_id == "right_arm") {
        assert(wrench_sensor_ip != "");
        if (*is_leader_arm_) {
          right_sri_interface_ = std::make_shared<SRIInterface>(
                                 wrench_sensor_ip,
                                 this->get_logger(),
                            0,
                            Eigen::Vector3d::Zero(),
                            Eigen::VectorXd::Zero(kChannels),
                Eigen::Vector3d(0.0, 0.0, 0.0265),
             -3 * M_PI / 4.0,
                                  static_cast<size_t>(freq_),
                                  window_size_);
          RCLCPP_INFO(this->get_logger(), "Right leader arm SRI interface initialized");
        }
        else {
          right_sri_interface_ = std::make_shared<SRIInterface>(
                                 wrench_sensor_ip,
                                 this->get_logger(),
                            0,
                            Eigen::Vector3d::Zero(),
                            Eigen::VectorXd::Zero(kChannels),
                Eigen::Vector3d(0.0, 0.0, 0.0387),
             0.0,
                                  static_cast<size_t>(freq_),
                                  window_size_);
          RCLCPP_INFO(this->get_logger(), "Right follower arm SRI interface initialized");
        }
      }
      else {
        assert(wrench_sensor_ip_1 != "");
        if (*is_leader_arm_) {
          right_sri_interface_ = std::make_shared<SRIInterface>(
                                 wrench_sensor_ip_1,
                                 this->get_logger(),
                            0,
                            Eigen::Vector3d::Zero(),
                            Eigen::VectorXd::Zero(kChannels),
                Eigen::Vector3d(0.0, 0.0, 0.0265),
             -3 * M_PI / 4.0,
                                  static_cast<size_t>(freq_),
                                  window_size_);
          RCLCPP_INFO(this->get_logger(), "Right leader arm SRI interface initialized");
        }
        else {
          right_sri_interface_ = std::make_shared<SRIInterface>(
                                 wrench_sensor_ip_1,
                                 this->get_logger(),
                            0,
                            Eigen::Vector3d::Zero(),
                            Eigen::VectorXd::Zero(kChannels),
                Eigen::Vector3d(0.0, 0.0, 0.0387),
             0.0,
                                  static_cast<size_t>(freq_),
                                  window_size_);
          RCLCPP_INFO(this->get_logger(), "Right follower arm SRI interface initialized");
        }
      }
    }

    loop_rate_ = std::make_shared<rclcpp::Rate>(freq_);

    left_options_ =
        std::make_shared<rclcpp_action::Client<EJP>::SendGoalOptions>();
    right_options_ =
        std::make_shared<rclcpp_action::Client<EJP>::SendGoalOptions>();

    if (*is_leader_arm_) {
      left_arm_client_ptr_ = rclcpp_action::create_client<EJP>(
      this->get_node_base_interface(), this->get_node_graph_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
      "/left_leader_arm/control_interface/execute/joint/positions");
      right_arm_client_ptr_ = rclcpp_action::create_client<EJP>(
      this->get_node_base_interface(), this->get_node_graph_interface(),
      this->get_node_logging_interface(),
      this->get_node_waitables_interface(),
       "/right_leader_arm/control_interface/execute/joint/positions");

      left_pose_subscriber_ = this->create_subscription<PoseStamped>(
    "/left_leader_arm/control_interface/pose", 10,
    [this](const PoseStamped &msg) { leftPoseCb(msg); });

      right_pose_subscriber_ = this->create_subscription<PoseStamped>(
    "/right_leader_arm/control_interface/pose", 10,
    [this](const PoseStamped &msg) { rightPoseCb(msg); });
    }
    else {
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

      left_pose_subscriber_ = this->create_subscription<PoseStamped>(
    "/left_arm/control_interface/pose", 10,
    [this](const PoseStamped &msg) { leftPoseCb(msg); });

      right_pose_subscriber_ = this->create_subscription<PoseStamped>(
    "/right_arm/control_interface/pose", 10,
    [this](const PoseStamped &msg) { rightPoseCb(msg); });
    }

    left_arm_done_ = std::make_shared<bool>(false);
    right_arm_done_ = std::make_shared<bool>(false);

    continue_ = std::make_shared<bool>(false);

    left_gravity_ = std::make_shared<Eigen::Vector3d>(Eigen::Vector3d::Zero());
    right_gravity_ = std::make_shared<Eigen::Vector3d>(Eigen::Vector3d::Zero());
  }

  Eigen::Vector3d getLeftGravity() const { return *left_gravity_; }

  Eigen::Vector3d getRightGravity() const { return *right_gravity_; }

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
    RCLCPP_INFO(this->get_logger(), "On sending bimanual goals");
    // DO NOT add const to these options

    if (!left_arm_client_ptr_->wait_for_action_server(1s) ||
        !right_arm_client_ptr_->wait_for_action_server(1s)) {
      return false;
    }

    // Create promises and futures for synchronization
    std::promise<bool> left_promise;
    std::future<bool> left_future = left_promise.get_future();

    std::promise<bool> right_promise;
    std::future<bool> right_future = right_promise.get_future();

    // Once set_value is called, the future associated with this promise becomes
    // ready.
    left_options_->result_callback =
        [this, &left_promise](const GoalHandleEJP::WrappedResult &result) {
          leftArmResultCb(result);
          left_promise.set_value(*left_arm_done_);
        };
    right_options_->result_callback =
        [this, &right_promise](const GoalHandleEJP::WrappedResult &result) {
          rightArmResultCb(result);
          right_promise.set_value(*right_arm_done_);
        };

    // The future returned by async_send_goal is not helpful
    left_arm_client_ptr_->async_send_goal(left_goal_msg, *left_options_);
    right_arm_client_ptr_->async_send_goal(right_goal_msg, *right_options_);

    // Wait for both futures
    left_future.wait();
    right_future.wait();
    if (*left_arm_done_ && *right_arm_done_) {
      *left_arm_done_ = false;
      *right_arm_done_ = false;
      return true;
    }else {
      if (!*left_arm_done_) {
        RCLCPP_ERROR(this->get_logger(), "Left arm goal failed.");
      }
      else RCLCPP_ERROR(this->get_logger(), "Right arm goal failed.");
      *left_arm_done_ = false;
      *right_arm_done_ = false;
      return false;
    }
  }

  bool sendRightArmGoal(const EJP::Goal &right_goal_msg) const {
    RCLCPP_INFO(this->get_logger(), "On sending right arm goals");
    // DO NOT add const to these options

    if (!right_arm_client_ptr_->wait_for_action_server(1s)) {
      return false;
      }

    // Create promises and futures for synchronization
    std::promise<bool> right_promise;
    std::future<bool> right_future = right_promise.get_future();

    // Once set_value is called, the future associated with this promise becomes
    // ready.
    right_options_->result_callback =
        [this, &right_promise](const GoalHandleEJP::WrappedResult &result) {
          rightArmResultCb(result);
          right_promise.set_value(*right_arm_done_);
    };

    // The future returned by async_send_goal is not helpful
    right_arm_client_ptr_->async_send_goal(right_goal_msg, *right_options_);

    // Wait for both futures
    right_future.wait();
    if (*right_arm_done_) {
      *right_arm_done_ = false;
      return true;
    }
    else return false;
  }

  bool sendLeftArmGoal(const EJP::Goal &left_goal_msg) const {
    RCLCPP_INFO(this->get_logger(), "On sending left arm goals");
    // DO NOT add const to these options

    if (!left_arm_client_ptr_->wait_for_action_server(1s)) {
      return false;
    }

    // Create promises and futures for synchronization
    std::promise<bool> left_promise;
    std::future<bool> left_future = left_promise.get_future();

    // Once set_value is called, the future associated with this promise becomes
    // ready.
    left_options_->result_callback =
        [this, &left_promise](const GoalHandleEJP::WrappedResult &result) {
          leftArmResultCb(result);
          left_promise.set_value(*left_arm_done_);
    };

    // The future returned by async_send_goal is not helpful
    left_arm_client_ptr_->async_send_goal(left_goal_msg, *left_options_);

    // Wait for both futures
    left_future.wait();
    if (*left_arm_done_) {
      *left_arm_done_ = false;
      return true;
    }
    else return false;
  }

  void leftArmResultCb(const GoalHandleEJP::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "Left arm SUCCESS");
      *left_arm_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Left arm ABORTED" << std::endl;
      *left_arm_done_ = false;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Left arm CANCELED" << std::endl;
      *left_arm_done_ = false;
      return;
    default:
      *left_arm_done_ = false;
      return;
    }
  }

  void rightArmResultCb(const GoalHandleEJP::WrappedResult &result) const {
    switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(this->get_logger(), "Right arm SUCCESS");
      *right_arm_done_ = true;
      break;
    case rclcpp_action::ResultCode::ABORTED:
      std::cout << "Right arm ABORTED" << std::endl;
      *right_arm_done_ = false;
      return;
    case rclcpp_action::ResultCode::CANCELED:
      std::cout << "Right arm CANCELED" << std::endl;
      *right_arm_done_ = false;
      return;
    default:
      *right_arm_done_ = false;
      return;
    }
  }

  void getLeftMeanMeasurements(Eigen::VectorXd &mean_measurements) const {
    int count = 0;
    Eigen::VectorXd sum = Eigen::VectorXd::Zero(kChannels);
    while (rclcpp::ok()) {
      if (!left_sri_interface_->updateReadingsOnce()) {
        continue;
      }
      Eigen::VectorXd readings;
      left_sri_interface_->getFilteredReadings(readings);

      if (count < kN && count >= static_cast<int>(kN / 4)) {
        sum += readings;
        count++;
      } else if (count < static_cast<int>(kN / 4)){
        count++;
      } else break;
      loop_rate_->sleep();
    }
    mean_measurements = sum / static_cast<double>(kN * 3 / 4);
  }

  void getRightMeanMeasurements(Eigen::VectorXd &mean_measurements) const {
    int count = 0;
    Eigen::VectorXd sum = Eigen::VectorXd::Zero(kChannels);
    while (rclcpp::ok()) {
      if (!right_sri_interface_->updateReadingsOnce()) {
        continue;
      }

      Eigen::VectorXd readings;
      right_sri_interface_->getFilteredReadings(readings);

      if (count < kN && count >= static_cast<int>(kN / 4)) {
        sum += readings;
        count++;
      } else if (count < static_cast<int>(kN / 4)){
        count++;
      } else break;
      loop_rate_->sleep();
    }
    mean_measurements = sum / static_cast<double>(kN * 3 / 4);
  }

  Eigen::Vector3d getLeftSriSensorPosToFlange() const {
    return left_sri_interface_->getSensorPosToFlange();
  }

  Eigen::Vector3d getRightSriSensorPosToFlange() const {
    return right_sri_interface_->getSensorPosToFlange();
  }

  double getLeftSriSensorAngleZToFlange() const {
    return left_sri_interface_->getSensorAngleZToFlange();
  }

  double getRightSriSensorAngleZToFlange() const {
    return right_sri_interface_->getSensorAngleZToFlange();
  }

  size_t getFreq() const {
    return freq_;
  }

  size_t getWindowSize() const {
    return window_size_;
  }

private:
  std::shared_ptr<SRIInterface> left_sri_interface_;
  std::shared_ptr<SRIInterface> right_sri_interface_;

  rclcpp_action::Client<EJP>::SharedPtr left_arm_client_ptr_;
  rclcpp_action::Client<EJP>::SharedPtr right_arm_client_ptr_;

  std::shared_ptr<rclcpp_action::Client<EJP>::SendGoalOptions> left_options_;
  std::shared_ptr<rclcpp_action::Client<EJP>::SendGoalOptions> right_options_;

  std::shared_ptr<bool> left_arm_done_;
  std::shared_ptr<bool> right_arm_done_;

  std::shared_ptr<bool> continue_;

  rclcpp::Subscription<PoseStamped>::SharedPtr left_pose_subscriber_;
  rclcpp::Subscription<PoseStamped>::SharedPtr right_pose_subscriber_;

  std::shared_ptr<Eigen::Vector3d> left_gravity_;
  std::shared_ptr<Eigen::Vector3d> right_gravity_;

  std::shared_ptr<rclcpp::Rate> loop_rate_;
  std::shared_ptr<bool> is_kFlange_;
  std::shared_ptr<bool> is_leader_arm_;

  size_t freq_;
  size_t window_size_;

  void leftPoseCb(const PoseStamped &msg) const {
    Eigen::Matrix4d m;
    if (*is_kFlange_) {
      Eigen::Matrix4d base_t_f;
      geometryPoseToEigenMatrix(msg.pose, base_t_f);
      Eigen::Matrix4d const f_t_s = left_sri_interface_->getSensorToFlangeMatrix();
      m = base_t_f * f_t_s;
    }
    else {
      Eigen::Matrix4d base_t_e, flange_t_ee, ee_t_flange;
      geometryPoseToEigenMatrix(msg.pose, base_t_e);
      if (*is_leader_arm_) {
        frankaPoseArrayToEigenMatrix(m_ee_to_f_leader_arm_array, flange_t_ee);
      }
      else frankaPoseArrayToEigenMatrix(m_ee_to_f_follower_arm_array, flange_t_ee);

      getSE3Inverse(flange_t_ee, ee_t_flange);

      Eigen::Matrix4d const f_t_s = left_sri_interface_->getSensorToFlangeMatrix();
      m = base_t_e * ee_t_flange * f_t_s;
    }

    const Eigen::Vector3d gravity(0, 0, -9.81);
    *left_gravity_ = m.block<3, 3>(0, 0).transpose() * gravity;
  }

  void rightPoseCb(const PoseStamped &msg) const {
    Eigen::Matrix4d m;
    if (*is_kFlange_) {
      Eigen::Matrix4d base_t_f;
      geometryPoseToEigenMatrix(msg.pose, base_t_f);
      Eigen::Matrix4d const f_t_s = right_sri_interface_->getSensorToFlangeMatrix();
      m = base_t_f * f_t_s;
    }
    else {
      Eigen::Matrix4d base_t_e, flange_t_ee, ee_t_flange;
      geometryPoseToEigenMatrix(msg.pose, base_t_e);
      if (*is_leader_arm_) {
        frankaPoseArrayToEigenMatrix(m_ee_to_f_leader_arm_array, flange_t_ee);
      }
      else frankaPoseArrayToEigenMatrix(m_ee_to_f_follower_arm_array, flange_t_ee);

      getSE3Inverse(flange_t_ee, ee_t_flange);

      Eigen::Matrix4d const f_t_s = right_sri_interface_->getSensorToFlangeMatrix();
      m = base_t_e * ee_t_flange * f_t_s;
    }

    const Eigen::Vector3d gravity(0, 0, -9.81);
    *right_gravity_ = m.block<3, 3>(0, 0).transpose() * gravity;
  }
};

void printResult(const double &mass, const Eigen::Vector3d &com_position,
                 const Eigen::Vector3d &f_bias, const Eigen::Vector3d &t_bias,
                 const bool &is_left) {
  std::cout << "-------------------------------------------------------------"
            << std::endl;
  if (is_left) {
    std::cout << "Left FT sensor calibration estimate:" << std::endl;
  } else {
    std::cout << "Right FT sensor calibration estimate:" << std::endl;
  }

  std::cout << "Mass: " << mass << std::endl << std::endl;

  std::cout << "Center of mass position (relative to FT sensor frame):"
            << std::endl;
  std::cout << "[" << com_position(0) << ", " << com_position(1) << ", "
            << com_position(2) << "]";
  std::cout << std::endl << std::endl;

  std::cout << "FT bias: " << std::endl;
  std::cout << "[" << f_bias(0) << ", " << f_bias(1) << ", " << f_bias(2)
            << ", ";
  std::cout << t_bias(0) << ", " << t_bias(1) << ", " << t_bias(2) << "]";
  std::cout << std::endl << std::endl;

  std::cout << "-------------------------------------------------------------"
            << std::endl;
}

void writeParametersToYAML(const bool &is_leader_arm,
                           const std::string &filename, const double &mass,
                           const Eigen::Vector3d &com_position,
                           const Eigen::Vector3d &f_bias,
                           const Eigen::Vector3d &t_bias, const bool &is_left,
                           const Eigen::Vector3d &sensor_pos_to_flange,
                           const double &sensor_angleZ_to_flange,
                           const size_t &freq,
                           const size_t &window_size) {
  YAML::Emitter emitter;

  emitter << YAML::BeginMap;
  if (is_left && is_leader_arm) {
    emitter << YAML::Key << "left_leader_arm";
  }
  else if (is_left && !is_leader_arm) {
    emitter << YAML::Key << "left_arm";
  }
  else if (!is_left && is_leader_arm) {
    emitter << YAML::Key << "right_leader_arm";
  }
  else {
    emitter << YAML::Key << "right_arm";
  }
  emitter << YAML::Value << YAML::BeginMap;
  emitter << YAML::Key << "control_interface";
  emitter << YAML::Value << YAML::BeginMap;
  emitter << YAML::Key << "ros__parameters";
  emitter << YAML::Value << YAML::BeginMap;
  emitter << YAML::Key << "gripper_mass" << YAML::Value << mass;
  emitter << YAML::Key << "gripper_com" << YAML::Value << YAML::Flow
          << YAML::BeginSeq << com_position(0) << com_position(1)
          << com_position(2) << YAML::EndSeq;
  emitter << YAML::Key << "sensor_bias" << YAML::Value << YAML::Flow
          << YAML::BeginSeq << f_bias(0) << f_bias(1) << f_bias(2) << t_bias(0)
          << t_bias(1) << t_bias(2) << YAML::EndSeq;
  emitter << YAML::Key << "sensor_pos_to_flange" << YAML::Value << YAML::Flow
          << YAML::BeginSeq << sensor_pos_to_flange(0) << sensor_pos_to_flange(1) << sensor_pos_to_flange(2) << YAML::EndSeq;
  emitter << YAML::Key << "sensor_angleZ_to_flange" << YAML::Value << sensor_angleZ_to_flange;
  emitter << YAML::Key << "freq" << YAML::Value << freq;
  emitter << YAML::Key << "window_size" << YAML::Value << window_size;
  emitter << YAML::EndMap; // ros__parameters
  emitter << YAML::EndMap; // control_interface
  emitter << YAML::EndMap; // namespace

  std::ofstream fout(filename);
  fout << emitter.c_str();
}
} // namespace ft_sensor_identification

using namespace ft_sensor_identification;
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  if (argc != 3 && argc != 4) {
    std::cout << "Usage: " << argv[0] << " <arm_id> "
              << "<wrench_sensor_ip> " << "<wrench_sensor_ip_1> "
              << std::endl
              << "arm_id can be left_arm, right_arm or bimanual arms." << std::endl
              << "wrench_sensor_ip_1 can be omitted if arm_id is not <bimanual_arms>." << std::endl;
  }
  std::string arm_id = argv[1];
  std::string wrench_sensor_ip = argv[2];
  std::string wrench_sensor_ip_1 = "";

  assert(arm_id == "left_arm" || arm_id == "right_arm" || arm_id == "bimanual_arms");

  if (arm_id == "bimanual_arms") {
    wrench_sensor_ip_1 = argv[3];
  }

  bool is_kFlange;
  find_out_pose_attached_frame(is_kFlange);
  assert(is_kFlange == true || is_kFlange == false);
  bool is_leader_arm;
  find_out_arm_type(is_leader_arm);
  assert(is_leader_arm == true || is_leader_arm == false);

  auto executor = std::make_shared<CalibrationExecutor>(arm_id, is_kFlange, is_leader_arm, wrench_sensor_ip, wrench_sensor_ip_1);

  auto left_calibrator = FTSensorCalibrator(executor->get_logger());
  auto right_calibrator = FTSensorCalibrator(executor->get_logger());


  std::thread spin_thread([executor] { spin(executor); });

  auto cleanup = [&] {
    spin_thread.join();
    rclcpp::shutdown();
    return 0;
  };

  std::cout << "WARNING: This example will move the robot! "
          << "Please make sure to have the user stop button at hand!" << std::endl
          << "Press Enter to continue..." << std::endl;
  std::cin.ignore();

  // Home all
  EJP::Goal left_arm_goal;
  EJP::Goal right_arm_goal;
  if (arm_id == "left_arm" || arm_id == "bimanual_arms"){
    if (is_leader_arm) {
      CalibrationExecutor::buildArmGoal("left_leader_arm", EJP::Goal::ABSOLUTE,
                                        {0.261302, -0.227845, -0.340666, -1.90779, 0.66526, 2.40271, -0.229082},
                                        left_arm_goal);
    }
    else {
      CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                  {0.261302, -0.227845, -0.340666, -1.90779, 0.66526, 2.40271, -0.229082},
                                  left_arm_goal);
    }
    if (!executor->sendLeftArmGoal(left_arm_goal)) {
      cleanup();
    }
  }
  else if (arm_id == "right_arm" || arm_id == "bimanual_arms") {
    if (is_leader_arm) {
      CalibrationExecutor::buildArmGoal("right_leader_arm", EJP::Goal::ABSOLUTE,
                                  {0.112205, -0.208945, -0.00298256, -1.81346, -0.61992, 2.35145, 1.83093},
                                  right_arm_goal);
    }
    else {
      CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                  {0.112205, -0.208945, -0.00298256, -1.81346, -0.61992, 2.35145, 1.83093},
                                  right_arm_goal);
    }
    if (!executor->sendRightArmGoal(right_arm_goal)) {
      cleanup();
    }
  }
  std::this_thread::sleep_for(std::chrono::seconds(5));

  std::vector<std::vector<double>> joint_positions_left = {
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.34379, -0.111267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.04379, 0.311267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.74379, 0.711267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.44379, 1.111267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.14379, 1.511267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 0.84379, 1.811267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.3, 2.111267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.64379, 0.311267},
    {-0.208357, 0.069989, 0.611, -1.62, 0.197, 2.262, -0.440},
    {-0.208357, 0.069989, 0.611, -1.62, 0.297, 2.562, 0.0},
    {-0.208357, 0.069989, 0.611, -1.62, 0.397, 2.862, 0.4},
    {-0.208357, 0.069989, 0.611, -1.62, 0.497, 3.162, 0.8},
    {-0.208357, 0.069989, 0.611, -1.62, 0.597, 3.462, 1.2},
    {-0.208357, 0.069989, 0.611, -1.62, 0.697, 3.762, 1.6},
    {-0.208357, 0.069989, 0.611, -1.62, -0.834, 2.842, -0.44},
    {-0.208357, 0.069989, 0.611, -1.62, -0.834, 3.142, 0.0},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -1.5},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -1.2},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -0.9},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -0.6},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -0.3},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.0},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.3},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.6},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.9},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 1.2},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 1.5},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 1.8},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 2.1},
  };

  std::vector<std::vector<double>> joint_positions_right = {
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.62079, 1.23413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.92079, 1.63413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 3.32079, 2.03413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 3.62079, 2.43413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 4.0, 2.73413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 4.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.0, 0.43413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 1.7, 0.03413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 1.4, -0.4},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 1.0, -0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 0.7, -1.13413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -2.0, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -2.3, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -2.65, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.1, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -0.7, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -0.4, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -0.1, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 0.25, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 0.65, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.4, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.7, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, 0.5413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, 0.2413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -0.2},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -0.6},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -1.0},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -1.4},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -1.8},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -2.1},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -2.5},
    {0.282112,-0.0416392,-0.253889,-1.62714,1.54904,1.00897,-1.6524},
    {0.286141,-0.0135798,-0.276478,-1.32381,0.785767,1.15532,-1.49311},
    {0.286291,0.0133045,-0.291288,-1.32378,0.536472,1.42294,-1.23894},
    {0.286185,-0.00936496,-0.180282,-1.31099,0.0861397,1.66965,-0.566505},
    {0.290266,-0.0571164,-0.116427,-1.42191,-2.35593,2.33261,-0.565571},
    // {0.298816,-0.101366,-0.0676632,-1.44073,-2.81344,2.25622,-1.1122},
};

  if (arm_id == "right_arm" || arm_id == "bimanual_arms") {
    for (const auto &joint_position : joint_positions_right) {
      if (is_leader_arm) {
        CalibrationExecutor::buildArmGoal("right_leader_arm", EJP::Goal::ABSOLUTE,
                                  joint_position, right_arm_goal);
      }
      else {
        CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                                  joint_position, right_arm_goal);
      }
      if (!executor->sendRightArmGoal(right_arm_goal)) {
        cleanup();
      }

      std::this_thread::sleep_for(std::chrono::seconds(1));

      Eigen::Vector3d right_gravity = executor->getRightGravity();
      std::cout << "Right gravity: " << right_gravity.transpose() << std::endl;

      Eigen::VectorXd right_mean_measurements;
      executor->getRightMeanMeasurements(right_mean_measurements);

      right_calibrator.addMeasurement(right_mean_measurements, right_gravity);
      std::cout << "Right Measurement: " << right_mean_measurements.transpose() << std::endl;
    }
    double right_mass;
    Eigen::Vector3d right_com_position;
    Eigen::Vector3d right_f_bias;
    Eigen::Vector3d right_t_bias;
    right_calibrator.getCalibration(right_mass, right_com_position, right_f_bias,
                                    right_t_bias);
    printResult(right_mass, right_com_position, right_f_bias, right_t_bias,
                false);

    if (is_leader_arm) {
      const auto right_config_path =
          getPackageFilePath("minder1_bringup", "/config/right_leader_gripper_params.yaml");
      std::cout << "Writing to right config: " << right_config_path << std::endl;
      writeParametersToYAML(is_leader_arm, right_config_path, right_mass, right_com_position,
                            right_f_bias, right_t_bias, false, executor->getRightSriSensorPosToFlange(),
                            executor->getRightSriSensorAngleZToFlange(), executor->getFreq(), executor->getWindowSize());
    }
    else {
      const auto right_config_path =
          getPackageFilePath("minder1_bringup", "/config/right_follower_gripper_params.yaml");
      std::cout << "Writing to right config: " << right_config_path << std::endl;
      writeParametersToYAML(is_leader_arm, right_config_path, right_mass, right_com_position,
                            right_f_bias, right_t_bias, false, executor->getRightSriSensorPosToFlange(),
                            executor->getRightSriSensorAngleZToFlange(), executor->getFreq(), executor->getWindowSize());
    }


    // Return to home position
    if (is_leader_arm) {
      CalibrationExecutor::buildArmGoal("right_leader_arm", EJP::Goal::ABSOLUTE,
                                  {0.109011, -0.197833, -0.0101403, -1.84282, -0.612742, 2.33575, 0.184927},
                                  right_arm_goal);
    }
    else{
      CalibrationExecutor::buildArmGoal("right_arm", EJP::Goal::ABSOLUTE,
                            {0.109011, -0.197833, -0.0101403, -1.84282, -0.612742, 2.33575, 0.184927},
                            right_arm_goal);
    }

    if (!executor->sendRightArmGoal(right_arm_goal)) {
        cleanup();
    }
    std::cout << "Right arm returned to home position successfully." << std::endl;
  }
  if (arm_id == "left_arm" || arm_id == "bimanual_arms") {
    for (const auto &joint_position : joint_positions_left) {
      if (is_leader_arm) {
        CalibrationExecutor::buildArmGoal("left_leader_arm", EJP::Goal::ABSOLUTE,
                                  joint_position, left_arm_goal);
      }
      else {
        CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                  joint_position, left_arm_goal);
      }
      if (!executor->sendLeftArmGoal(left_arm_goal)) {
        cleanup();
      }

      std::this_thread::sleep_for(std::chrono::seconds(1));

      Eigen::Vector3d left_gravity = executor->getLeftGravity();
      std::cout << "Left gravity: " << left_gravity.transpose() << std::endl;

      Eigen::VectorXd left_mean_measurements;
      executor->getLeftMeanMeasurements(left_mean_measurements);

      left_calibrator.addMeasurement(left_mean_measurements, left_gravity);
      std::cout << "Left Measurement: " << left_mean_measurements.transpose() << std::endl;
    }

    std::cout << "Left arm returned to home position successfully." << std::endl;
    double left_mass;
    Eigen::Vector3d left_com_position;
    Eigen::Vector3d left_f_bias;
    Eigen::Vector3d left_t_bias;
    left_calibrator.getCalibration(left_mass, left_com_position, left_f_bias,
                                   left_t_bias);
    printResult(left_mass, left_com_position, left_f_bias, left_t_bias, true);

    if (is_leader_arm) {
      const auto left_config_path =
          getPackageFilePath("minder1_bringup", "/config/left_leader_gripper_params.yaml");
      std::cout << "Writing to left config: " << left_config_path << std::endl;
      writeParametersToYAML(is_leader_arm, left_config_path, left_mass, left_com_position,
                            left_f_bias, left_t_bias, true, executor->getLeftSriSensorPosToFlange(),
                            executor->getLeftSriSensorAngleZToFlange(), executor->getFreq(), executor->getWindowSize());
    }
    else {
      const auto left_config_path =
          getPackageFilePath("minder1_bringup", "/config/left_follower_gripper_params.yaml");
      std::cout << "Writing to left config: " << left_config_path << std::endl;
      writeParametersToYAML(is_leader_arm, left_config_path, left_mass, left_com_position,
                            left_f_bias, left_t_bias, true, executor->getLeftSriSensorPosToFlange(),
                            executor->getLeftSriSensorAngleZToFlange(), executor->getFreq(), executor->getWindowSize());
    }

    // Return to home position.
    if (is_leader_arm) {
      CalibrationExecutor::buildArmGoal("left_leader_arm", EJP::Goal::ABSOLUTE,
                                  {0.261302, -0.227845, -0.340666, -1.90779, 0.66526, 2.40271, -0.229082},
                                  left_arm_goal);
    }else {
      CalibrationExecutor::buildArmGoal("left_arm", EJP::Goal::ABSOLUTE,
                                  {0.261302, -0.227845, -0.340666, -1.90779, 0.66526, 2.40271, -0.229082},
                                  left_arm_goal);
    }
    if (!executor->sendLeftArmGoal(left_arm_goal)) {
        cleanup();
    }
  }
  std::cout << "Please remember to change the 0 to 0.0 in the yaml file."<< std::endl;

  cleanup();
  return 0;
}
