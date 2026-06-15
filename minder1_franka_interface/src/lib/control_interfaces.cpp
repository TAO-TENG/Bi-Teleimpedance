// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#include <cassert>
#include <mutex>
#include <rclcpp/logger.hpp>

#include <franka/rate_limiting.h>

#include "minder1_franka_interface/control_interfaces.hpp"
#include "minder1_franka_interface/default_robot_behavior.hpp"
#include "minder1_franka_interface/franka_fr3_ik_helper.hpp"
#include "minder1_franka_interface/utils.hpp"
#include <franka_model/franka_bringup.h>

#include <eigen3/Eigen/Dense>

#include "robot_kit/mpic_trajectory.h"

#include <Eigen/Core>

#include <franka/robot.h>
#include <franka_model/gripper_controller.h>

#include "robot_kit/key_detect.h"

#include "robot_kit/common_tools.h"

#include "robot_kit/mpic_multirobot_trajectory.h"

#include "robot_kit/pose.h"

#include "qt/ros_qt_window.h"
#include "qt/ros_qt_sub_pub.h"

#include "imp/variable_imp.h"

#include <geometry_msgs/msg/wrench_stamped.hpp>

#include "biceps_curl/arm_sync.h"
#include "exp_interface/experiment_controller_base.h"
#include "exp_interface/experiment_factory.h"
#include "exp_interface/experiment_controller_base.h"
#include "exp_interface/biceps_curl_experiment.h"

namespace minder1_franka_interface {
BaseInterface::BaseInterface()
    : Node("control_interface"), logger_(this->get_logger()) {
  // Initialize external wrench sensor first because it takes a few secs to
  // start
  is_wrench_sensor_available_ = std::make_shared<bool>(false);

  bool use_wrench_sensor = false;
  this->declare_parameter("use_wrench_sensor", false);
  this->get_parameter("use_wrench_sensor", use_wrench_sensor);

  this->declare_parameter("pose_frame_id", "kEndEffector");
  this->get_parameter("pose_frame_id", pose_frame_id_);

  this->declare_parameter<int>("ros2_loop_rate", 200);
  this->get_parameter("ros2_loop_rate", ros_rate_);
  rate_ = std::make_shared<rclcpp::Rate>(ros_rate_);

  if (use_wrench_sensor) {
    std::string wrench_sensor_ip;
    this->declare_parameter("wrench_sensor_ip", "?");
    this->get_parameter("wrench_sensor_ip", wrench_sensor_ip);
    RCLCPP_INFO_STREAM(
        logger_,
        "Compensation parameters set for wrench sensor: " << wrench_sensor_ip);

    double gripper_mass = 0.0;
    this->declare_parameter("gripper_mass", 0.0);
    this->get_parameter("gripper_mass", gripper_mass);
    RCLCPP_INFO_STREAM(logger_, "Gripper mass: " << gripper_mass << "kg");

    std::vector<double> gripper_com;
    this->declare_parameter("gripper_com", std::vector<double>{});
    this->get_parameter("gripper_com", gripper_com);

    if (gripper_com.size() != 3) {
      throw std::runtime_error("'gripper_com' must contain 3 elements.");
    }

    Eigen::Vector3d gripper_com_vec =
        Eigen::Map<Eigen::Vector3d>(gripper_com.data());
    RCLCPP_INFO_STREAM(logger_,
                       "Center of mass: " << gripper_com_vec.transpose());

    std::vector<double> sensor_bias;
    this->declare_parameter("sensor_bias", std::vector<double>{});
    this->get_parameter("sensor_bias", sensor_bias);

    if (sensor_bias.size() != 6) {
      throw std::runtime_error("'sensor_bias' must contain 6 elements.");
    }
    Eigen::VectorXd sensor_bias_vec =
        Eigen::Map<Eigen::VectorXd>(sensor_bias.data(), sensor_bias.size());
    RCLCPP_INFO_STREAM(logger_, "Sensor bias: " << sensor_bias_vec.transpose());

    size_t window_size;
    this->declare_parameter<int>("window_size", 10);
    this->get_parameter("window_size", window_size);
    RCLCPP_INFO_STREAM(logger_, "Window size: " << window_size);

    std::vector<double> sensor_pos_to_flange;
    this->declare_parameter("sensor_pos_to_flange", std::vector<double>{});
    this->get_parameter("sensor_pos_to_flange", sensor_pos_to_flange);
    assert(sensor_pos_to_flange.size() == 3 && "sensor to flange pose array must have exactly 3 elements!");
    Eigen::Vector3d sensor_to_flange_pos;
    sensor_to_flange_pos << sensor_pos_to_flange[0], sensor_pos_to_flange[1], sensor_pos_to_flange[2];

    double sensor_angleZ_to_flange;
    this->declare_parameter("sensor_angleZ_to_flange", 0.0);
    this->get_parameter("sensor_angleZ_to_flange", sensor_angleZ_to_flange);
    RCLCPP_INFO_STREAM(logger_, "Sensor to flange pose: " << sensor_to_flange_pos[0] <<", " << sensor_to_flange_pos[1]
        << ", " << sensor_to_flange_pos[2] << ", " << sensor_angleZ_to_flange << ".");

    int sensor_rate;
    this->declare_parameter("freq", 0);
    this->get_parameter("freq", sensor_rate);
    if (sensor_rate != ros_rate_) {
        RCLCPP_WARN(logger_, "The frequency of ros2 does not match that configured during sensor calibration process.");
    }

    try {
      sri_interface_ = std::make_shared<SRIInterface>(
          wrench_sensor_ip, logger_, gripper_mass, gripper_com_vec,
          sensor_bias_vec, sensor_to_flange_pos, sensor_angleZ_to_flange, static_cast<size_t>(ros_rate_), window_size);
      *is_wrench_sensor_available_ = true;
    } catch (const std::runtime_error &e) {
      RCLCPP_WARN_STREAM(logger_,
                         "❌ Failed to initialize external wrench sensor at: "
                             << wrench_sensor_ip);
    }
    sensor_wrench_raw_publisher_ =
      this->create_publisher<WrenchStamped>("~/sensor_wrench_raw", 10);
    sensor_wrench_filtered_publisher_ =
      this->create_publisher<WrenchStamped>("~/sensor_wrench_filtered", 10);
    sensor_wrench_to_world_publisher_ =
      this->create_publisher<WrenchStamped>("~/sensor_wrench_to_world", 10);
    sensor_wrench_to_link0_publisher_ =
      this->create_publisher<WrenchStamped>("~/sensor_wrench_to_link0", 10);
    sensor_ee_wrench_to_link0_publisher_ =
      this->create_publisher<WrenchStamped>("~/sensor_ee_wrench_to_link0", 10);
    sensor_flange_wrench_publisher_ =
      this->create_publisher<WrenchStamped>("~/sensor_flange_wrench", 10);
  } else {
    RCLCPP_INFO(logger_, "User didn't choose to use external wrench sensor. "
                         "Using joint torque sensors instead.");
    external_wrench_publisher_ =
      this->create_publisher<WrenchStamped>("~/external_wrench", 10);
    external_raw_wrench_publisher_ =
      this->create_publisher<WrenchStamped>("~/external_wrench_raw", 10);
    external_wrench_to_world_publisher_ =
      this->create_publisher<WrenchStamped>("~/external_wrench_to_world", 10);
    external_wrench_to_link0_publisher_ =
      this->create_publisher<WrenchStamped>("~/external_wrench_to_link0", 10);
    external_ee_wrench_to_link0_publisher_ =
      this->create_publisher<WrenchStamped >("~/external_ee_wrench_to_link0", 10);
  }

  external_wrench_decay_factor_ = std::make_shared<double>(1.0);

  if (!franka::hasRealtimeKernel()) {
    RCLCPP_WARN(logger_,
                "You are not using a real-time kernel. Using a real-time "
                "kernel is strongly "
                "recommended! Information about how to set up a real-time "
                "kernel can be found here: "
                "https://frankaemika.github.io/docs/"
                "installation_linux.html#setting-up-the-real-time-kernel");
  } else {
    RCLCPP_DEBUG(logger_, "Realtime kernel exists");
  }

  // Initialize Franka arm
  this->declare_parameter("robot_ip", "?");
  this->declare_parameter("arm_id", "?");

  robot_ip_ = this->get_parameter("robot_ip").as_string();
  arm_id_ = this->get_parameter("arm_id").as_string();

  auto rt_config = franka::RealtimeConfig::kEnforce;
  robot_ = std::make_shared<franka::Robot>(robot_ip_, rt_config);
  model_ = std::make_shared<franka::Model>(robot_->loadModel());
  RCLCPP_INFO(logger_, "🔗 Connected to %s at %s", arm_id_.c_str(),
              robot_ip_.c_str());

  const auto default_behavior = getDefaultCollisionBehaviorRequest();
  setFullCollisionBehavior(default_behavior);

  const auto default_joint_stiffness = getDefaultJointStiffnessRequest();
  setJointStiffness(default_joint_stiffness);

  // Change the stiffness frame (default be the ee frame) to be the flange
  // frame, as the leader arm and follower arm could have different ee frame
  const auto robot_state = robot_->readOnce();
  Eigen::Matrix4d m_f_to_ee, m_ee_to_f;
  frankaPoseArrayToEigenMatrix(robot_state.F_T_EE, m_f_to_ee);

  getSE3Inverse(m_f_to_ee, m_ee_to_f);

  std::array<double, 16> ee_to_f_array{};
  eigenMatrixToFrankaPoseArray(m_ee_to_f, ee_to_f_array);
  robot_->setK(ee_to_f_array);

  this->declare_parameter("discount_factors", std::vector<double>{});
  this->get_parameter("discount_factors", discount_factors_);
  RCLCPP_INFO(logger_, "🎲 Discount factors set as:");
  logArrayLike(logger_, discount_factors_);

  // Initialize Drake
  this->declare_parameter("drake_description", "");
  std::string drake_description;
  this->get_parameter("drake_description", drake_description);

  joint_names_ = std::make_shared<std::vector<std::string>>();
  *joint_names_ = {arm_id_ + "_joint1", arm_id_ + "_joint2",
                   arm_id_ + "_joint3", arm_id_ + "_joint4",
                   arm_id_ + "_joint5", arm_id_ + "_joint6",
                   arm_id_ + "_joint7"};

  if (drake_description.empty()) {
    drake_interface_ = nullptr;
    RCLCPP_WARN(logger_,
                "Drake interface is disabled due to no robot description");
  } else {
    drake_interface_ = std::make_shared<DrakeInterface>(
        logger_, drake_description, discount_factors_, *joint_names_);
  }

  // Create services
  get_joint_positions_service_ = create_service<std_srvs::srv::Trigger>(
      "~/get_joint_positions",
      [this](
          const std::shared_ptr<std_srvs::srv::Trigger::Request> &request,
          const std::shared_ptr<std_srvs::srv::Trigger::Response> &response) {
        getJointPositionsCallback(request, response);
      });

  set_intuitive_joint_stiffness_service_ =
      this->create_service<SetIntuitiveJointStiffness>(
          "~/set_intuitive_joint_stiffness",
          [this](
              const SetIntuitiveJointStiffness::Request::SharedPtr &req,
              const SetIntuitiveJointStiffness::Response::SharedPtr
                  &resp) { setIntuitiveJointStiffnessCb(req, resp); });

  // Get the transform matrix of frame robot_link0 in base frame and initialize the home joint position
  Eigen::Matrix3d rotation;
  double x, y, z;
  this->declare_parameter("initial_joint_position_type", "for_F2");
  this->get_parameter("initial_joint_position_type", initial_joint_position_type_);
  if (arm_id_.find("right") != std::string::npos) {
      constexpr double roll = 1.3685242;
      constexpr double pitch=0.91321796;
      constexpr double yaw = 0.61683434;
      x = 0.02713;
      y= -0.07009;
      z = 0.5;
      rotation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())
             * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
             * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
      m_o_to_base = Eigen::Matrix4d::Identity();
      m_o_to_base.block<3,3>(0,0) = rotation;
      m_o_to_base.block<3,1>(0,3) = Eigen::Vector3d(x, y, z);
      homeJointArray_.resize(7);
      std::array<double, 16> home_matrix_array;
      if (initial_joint_position_type_ == "for_Curi"){
        homeJointArray_ << 0.109011, -0.197833, -0.0101403, -1.84282, -0.612742, 2.33575, 0.184927;
        home_matrix_array = {-0.507771,0.403207,-0.76131,0,
                               0.522977,0.846516,0.0995252,0,
                               0.684591,-0.347611,-0.640704,0,
                               0.560691,0.034608,0.672586,1};
      }
      else if (initial_joint_position_type_ == "for_F2"){
        homeJointArray_ << 0.245936, -0.214363, -0.167631, -1.92997, -0.907806, 2.43863, 0.315294;
        home_matrix_array = {0.00485131,0.376972,-0.926212,0,
                                0.587555,0.748406,0.307682,0,
                                0.80917,-0.545693,-0.217861,0,
                                0.36953,0.1087,0.725212,1};
      }
      else
        RCLCPP_ERROR(logger_, "The param 'initial_joint_position_type' is invalid.");

      RCLCPP_INFO(logger_, "🎲 Right arm home joint position set as:");;
      logArrayLike(logger_, homeJointArray_);
      frankaPoseArrayToEigenMatrix(home_matrix_array, homeTransformMatrix_);
      Eigen::Affine3d current_transform(homeTransformMatrix_);
      Eigen::Vector3d current_position(current_transform.translation());
  }
  else if (arm_id_.find("left") != std::string::npos) {
      constexpr double roll = -1.3685242;
      constexpr double pitch=0.91321796;
      constexpr double yaw = -0.61683434;
      x = 0.02713;
      y= 0.07009;
      z = 0.5;
      rotation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ())
             * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY())
             * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
      m_o_to_base = Eigen::Matrix4d::Identity();
      m_o_to_base.block<3,3>(0,0) = rotation;
      m_o_to_base.block<3,1>(0,3) = Eigen::Vector3d(x, y, z);
      homeJointArray_.resize(7);
      std::array<double, 16> home_matrix_array;
      if (initial_joint_position_type_ == "for_Curi"){
          homeJointArray_ << 0.261302, -0.227845, -0.340666, -1.90779, 0.66526, 2.40271, -0.229082;
          home_matrix_array = {-0.529165,0.847833,-0.034118,0,
                               0.481689,0.333256,0.810504,0,
                               0.698542,0.412456,-0.584739,0,
                               0.557626,-0.048167,0.654551,1};
      }
      else if (initial_joint_position_type_ == "for_F2"){
          homeJointArray_ << 0.0391222, -0.227755, -0.106208, -1.97849, 0.865444, 2.45966, -0.328747;
          home_matrix_array = {-0.0633092,0.208937,0.975878,0,
                                0.634907,-0.746008,0.200911,0,
                                 0.76999,0.632311,-0.0854266,0,
                                0.30126,0.0195245,0.828938,1
          };
      }
      else
          RCLCPP_ERROR(logger_, "The param 'initial_joint_position_type' is invalid.");

      RCLCPP_INFO(logger_, "🎲 Left arm home joint position set as:");
      logArrayLike(logger_, homeJointArray_);


      frankaPoseArrayToEigenMatrix(home_matrix_array, homeTransformMatrix_);
  }
  else {
      RCLCPP_WARN(logger_,
      "Unable to determine whether the current robot belongs to the left or right arm based on the arm_id.");
  }

  // Create state publishers
  current_full_joint_state_ = std::make_shared<JointState>();
  full_js_subscriber_ = this->create_subscription<JointState>(
      "/joint_states", 10,
      [this](const JointState &msg) { fullJointStatesCb(msg); });

  joint_states_publisher_ =
      this->create_publisher<JointState>("~/joint_states", 10);

  cartesian_pose_publisher_ = this->create_publisher<PoseStamped>("~/pose", 10);

  cartesian_pose_to_torso_publisher_ = this->create_publisher<PoseStamped>("~/pose_to_torso_link", 10);

  display_trajectory_publisher_ =
      this->create_publisher<DisplayTrajectory>("~/display_trajectory", 10);

  cartesian_flange_pos_publisher = this->create_publisher<Marker>("~/flange_pos", 10);

  cartesian_flange_z_axis_publisher = this->create_publisher<Marker>("~/flange_z_axis", 10);
}

void BaseInterface::fullJointStatesCb(const sensor_msgs::msg::JointState &msg) {
  *current_full_joint_state_ = msg;
  RCLCPP_INFO_ONCE(logger_,
                   "📡 First full joint state updated (show only once).");
}

void BaseInterface::displayJointTrajectoryInRViz(
    const JointTrajectory &joint_trajectory) const {
  DisplayTrajectory display_trajectory;
  display_trajectory.model_id = "minder1";

  moveit_msgs::msg::RobotState trajectory_start;
  trajectory_start.joint_state = *current_full_joint_state_;
  trajectory_start.joint_state.header.frame_id = "base_link";
  display_trajectory.trajectory_start = trajectory_start;

  moveit_msgs::msg::RobotTrajectory robot_trajectory;
  robot_trajectory.joint_trajectory = joint_trajectory;
  robot_trajectory.joint_trajectory.header.stamp = this->now();
  robot_trajectory.joint_trajectory.header.frame_id = "base_link";
  display_trajectory.trajectory.push_back(robot_trajectory);

  display_trajectory_publisher_->publish(display_trajectory);
}

franka::CartesianVelocities BaseInterface::preProcessCartesianVelocities(
    const franka::CartesianVelocities &cartesian_velocities) const {
  franka::CartesianVelocities filtered_velocity_command = cartesian_velocities;
  if (cartesian_velocity_low_pass_filter_active_) {
    for (size_t i = 0; i < 6; i++) {
      filtered_velocity_command.O_dP_EE.at(i) = franka::lowpassFilter(
          franka::kDeltaT, cartesian_velocities.O_dP_EE.at(i),
          current_state_.O_dP_EE_c.at(i), low_pass_filter_cut_off_freq);
    }
  }

  // If you are experiencing issues with robot error. You can try activating the
  // rate limiter. Rate limiter is default deactivated
  // (cartesian_velocity_command_rate_limit_active_)
  if (cartesian_velocity_command_rate_limit_active_) {
    filtered_velocity_command.O_dP_EE = franka::limitRate(
        franka::kMaxTranslationalVelocity,
        franka::kMaxTranslationalAcceleration, franka::kMaxTranslationalJerk,
        franka::kMaxRotationalVelocity, franka::kMaxRotationalAcceleration,
        franka::kMaxRotationalJerk, cartesian_velocities.O_dP_EE,
        current_state_.O_dP_EE_c, current_state_.O_ddP_EE_c);
  }

  return filtered_velocity_command;
}

franka::CartesianPose BaseInterface::preProcessCartesianPose(
    const franka::CartesianPose &cartesian_pose) const {
  franka::CartesianPose filtered_cartesian_pose = cartesian_pose;

  if (cartesian_pose_low_pass_filter_active_) {
    filtered_cartesian_pose.O_T_EE = franka::cartesianLowpassFilter(
        franka::kDeltaT, filtered_cartesian_pose.O_T_EE,
        current_state_.O_T_EE_c, low_pass_filter_cut_off_freq);
  }

  if (cartesian_pose_command_rate_limit_active_) {
    filtered_cartesian_pose.O_T_EE = franka::limitRate(
        franka::kMaxTranslationalVelocity,
        franka::kMaxTranslationalAcceleration, franka::kMaxTranslationalJerk,
        franka::kMaxRotationalVelocity, franka::kMaxRotationalAcceleration,
        franka::kMaxRotationalJerk, filtered_cartesian_pose.O_T_EE,
        current_state_.O_T_EE_c, current_state_.O_dP_EE_c,
        current_state_.O_ddP_EE_c);
  }

  return filtered_cartesian_pose;
}

void BaseInterface::setJointStiffness(
    const franka_msgs::srv::SetJointStiffness::Request::SharedPtr &req) {
  std::lock_guard lock(write_mutex_);
  std::array<double, 7> joint_stiffness{};
  std::copy(req->joint_stiffness.cbegin(), req->joint_stiffness.cend(),
            joint_stiffness.begin());
  robot_->setJointImpedance(joint_stiffness);
}

void BaseInterface::setCartesianStiffness(
    const franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr &req) {
  std::lock_guard lock(write_mutex_);
  std::array<double, 6> cartesian_stiffness{};
  std::copy(req->cartesian_stiffness.cbegin(), req->cartesian_stiffness.cend(),
            cartesian_stiffness.begin());
  robot_->setCartesianImpedance(cartesian_stiffness);
}

void BaseInterface::setLoad(
    const franka_msgs::srv::SetLoad::Request::SharedPtr &req) {
  std::lock_guard lock(write_mutex_);
  const double mass(req->mass);
  std::array<double, 3>
      center_of_mass{}; // NOLINT [readability-identifier-naming]
  std::copy(req->center_of_mass.cbegin(), req->center_of_mass.cend(),
            center_of_mass.begin());
  std::array<double, 9> load_inertia{};
  std::copy(req->load_inertia.cbegin(), req->load_inertia.cend(),
            load_inertia.begin());

  robot_->setLoad(mass, center_of_mass, load_inertia);
}

void BaseInterface::setTCPFrame(
    const franka_msgs::srv::SetTCPFrame::Request::SharedPtr &req) {
  std::lock_guard lock(write_mutex_);

  std::array<double, 16>
      transformation{}; // NOLINT [readability-identifier-naming]
  std::copy(req->transformation.cbegin(), req->transformation.cend(),
            transformation.begin());
  robot_->setEE(transformation);
}

void BaseInterface::setStiffnessFrame(
    const franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr &req) {
  std::lock_guard lock(write_mutex_);

  std::array<double, 16> transformation{};
  std::copy(req->transformation.cbegin(), req->transformation.cend(),
            transformation.begin());
  robot_->setK(transformation);
}

void BaseInterface::setForceTorqueCollisionBehavior(
    const franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::SharedPtr
        &req) {
  std::lock_guard lock(write_mutex_);

  std::array<double, 7> lower_torque_thresholds_nominal{};
  std::copy(req->lower_torque_thresholds_nominal.cbegin(),
            req->lower_torque_thresholds_nominal.cend(),
            lower_torque_thresholds_nominal.begin());
  std::array<double, 7> upper_torque_thresholds_nominal{};
  std::copy(req->upper_torque_thresholds_nominal.cbegin(),
            req->upper_torque_thresholds_nominal.cend(),
            upper_torque_thresholds_nominal.begin());
  std::array<double, 6> lower_force_thresholds_nominal{};
  std::copy(req->lower_force_thresholds_nominal.cbegin(),
            req->lower_force_thresholds_nominal.cend(),
            lower_force_thresholds_nominal.begin());
  std::array<double, 6> upper_force_thresholds_nominal{};
  std::copy(req->upper_force_thresholds_nominal.cbegin(),
            req->upper_force_thresholds_nominal.cend(),
            upper_force_thresholds_nominal.begin());

  robot_->setCollisionBehavior(
      lower_torque_thresholds_nominal, upper_torque_thresholds_nominal,
      lower_force_thresholds_nominal, upper_force_thresholds_nominal);
}

void BaseInterface::setFullCollisionBehavior(
    const franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr &req) {
  std::lock_guard lock(write_mutex_);

  std::array<double, 7> lower_torque_thresholds_acceleration{};
  std::copy(req->lower_torque_thresholds_acceleration.cbegin(),
            req->lower_torque_thresholds_acceleration.cend(),
            lower_torque_thresholds_acceleration.begin());
  std::array<double, 7> upper_torque_thresholds_acceleration{};
  std::copy(req->upper_torque_thresholds_acceleration.cbegin(),
            req->upper_torque_thresholds_acceleration.cend(),
            upper_torque_thresholds_acceleration.begin());
  std::array<double, 7> lower_torque_thresholds_nominal{};
  std::copy(req->lower_torque_thresholds_nominal.cbegin(),
            req->lower_torque_thresholds_nominal.cend(),
            lower_torque_thresholds_nominal.begin());
  std::array<double, 7> upper_torque_thresholds_nominal{};
  std::copy(req->upper_torque_thresholds_nominal.cbegin(),
            req->upper_torque_thresholds_nominal.cend(),
            upper_torque_thresholds_nominal.begin());
  std::array<double, 6> lower_force_thresholds_acceleration{};
  std::copy(req->lower_force_thresholds_acceleration.cbegin(),
            req->lower_force_thresholds_acceleration.cend(),
            lower_force_thresholds_acceleration.begin());
  std::array<double, 6> upper_force_thresholds_acceleration{};
  std::copy(req->upper_force_thresholds_acceleration.cbegin(),
            req->upper_force_thresholds_acceleration.cend(),
            upper_force_thresholds_acceleration.begin());
  std::array<double, 6> lower_force_thresholds_nominal{};
  std::copy(req->lower_force_thresholds_nominal.cbegin(),
            req->lower_force_thresholds_nominal.cend(),
            lower_force_thresholds_nominal.begin());
  std::array<double, 6> upper_force_thresholds_nominal{};
  std::copy(req->upper_force_thresholds_nominal.cbegin(),
            req->upper_force_thresholds_nominal.cend(),
            upper_force_thresholds_nominal.begin());
  robot_->setCollisionBehavior(
      lower_torque_thresholds_acceleration,
      upper_torque_thresholds_acceleration, lower_torque_thresholds_nominal,
      upper_torque_thresholds_nominal, lower_force_thresholds_acceleration,
      upper_force_thresholds_acceleration, lower_force_thresholds_nominal,
      upper_force_thresholds_nominal);
}

void BaseInterface::getJointPositionsCallback(
    const std_srvs::srv::Trigger::Request::SharedPtr & /*request*/,
    const std_srvs::srv::Trigger::Response::SharedPtr &response) {
  if (!readOnce()) {
    response->success = false;
    return;
  }

  response->message = arrayLikeToString(current_state_.q);
  response->success = true;
}

void BaseInterface::setJointStiffnessCallback(
    const franka_msgs::srv::SetJointStiffness::Request::SharedPtr &request,
    const franka_msgs::srv::SetJointStiffness::Response::SharedPtr &response) {
  auto set_joint_stiffness_function =
      [&](const franka_msgs::srv::SetJointStiffness::Request::SharedPtr &req) {
        setJointStiffness(req);
      };
  setGenericRobotParam<
      franka_msgs::srv::SetJointStiffness::Request::SharedPtr,
      franka_msgs::srv::SetJointStiffness::Response::SharedPtr>(
      set_joint_stiffness_function, request, response);
}

void BaseInterface::setCartesianStiffnessCallback(
    const franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr &request,
    const franka_msgs::srv::SetCartesianStiffness::Response::SharedPtr
        &response) {
  auto set_cartesian_stiffness_function =
      [&](const franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr
              &req) { setCartesianStiffness(req); };
  setGenericRobotParam<
      franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr,
      franka_msgs::srv::SetCartesianStiffness::Response::SharedPtr>(
      set_cartesian_stiffness_function, request, response);
}

void BaseInterface::setTCPFrameCallback(
    const franka_msgs::srv::SetTCPFrame::Request::SharedPtr &request,
    const franka_msgs::srv::SetTCPFrame::Response::SharedPtr &response) {
  auto set_tcp_frame_function =
      [&](const franka_msgs::srv::SetTCPFrame::Request::SharedPtr &req) {
        setTCPFrame(req);
      };
  setGenericRobotParam<franka_msgs::srv::SetTCPFrame::Request::SharedPtr,
                       franka_msgs::srv::SetTCPFrame::Response::SharedPtr>(
      set_tcp_frame_function, request, response);
}

void BaseInterface::setStiffnessFrameCallback(
    const franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr &request,
    const franka_msgs::srv::SetStiffnessFrame::Response::SharedPtr &response) {
  auto set_stiffness_frame_function =
      [&](const franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr &req) {
        setStiffnessFrame(req);
      };
  setGenericRobotParam<
      franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr,
      franka_msgs::srv::SetStiffnessFrame::Response::SharedPtr>(
      set_stiffness_frame_function, request, response);
}

void BaseInterface::setForceTorqueCollisionBehaviorCallback(
    const franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::SharedPtr
        &request,
    const franka_msgs::srv::SetForceTorqueCollisionBehavior::Response::SharedPtr
        &response) {
  auto set_force_torque_collision_behavior_function =
      [&](const franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::
              SharedPtr &req) { setForceTorqueCollisionBehavior(req); };
  setGenericRobotParam<
      franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::SharedPtr,
      franka_msgs::srv::SetForceTorqueCollisionBehavior::Response::SharedPtr>(
      set_force_torque_collision_behavior_function, request, response);
}

void BaseInterface::setFullCollisionBehaviorCallback(
    const franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr
        &request,
    const franka_msgs::srv::SetFullCollisionBehavior::Response::SharedPtr
        &response) {
  auto set_full_collision_behavior_function =
      [&](const franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr
              &req) { setFullCollisionBehavior(req); };
  setGenericRobotParam<
      franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr,
      franka_msgs::srv::SetFullCollisionBehavior::Response::SharedPtr>(
      set_full_collision_behavior_function, request, response);
}

void BaseInterface::setLoadCallback(
    const franka_msgs::srv::SetLoad::Request::SharedPtr &request,
    const franka_msgs::srv::SetLoad::Response::SharedPtr &response) {
  auto set_load_function =
      [&](const franka_msgs::srv::SetLoad::Request::SharedPtr &req) {
        setLoad(req);
      };
  setGenericRobotParam<franka_msgs::srv::SetLoad::Request::SharedPtr,
                       franka_msgs::srv::SetLoad::Response::SharedPtr>(
      set_load_function, request, response);
}

auto BaseInterface::errorRecoveryAction(
    const std::shared_ptr<
        rclcpp_action::ServerGoalHandle<franka_msgs::action::ErrorRecovery>>
        &goal_handle) const -> void {
  const auto result =
      std::make_shared<franka_msgs::action::ErrorRecovery::Result>();
  try {
    robot_->automaticErrorRecovery();
    goal_handle->succeed(result);
    RCLCPP_INFO(this->get_logger(), "Automatic recovery succeeded");
  } catch (const franka::CommandException &command_exception) {
    RCLCPP_ERROR(this->get_logger(),
                 "Command exception thrown during automatic error recovery %s",
                 command_exception.what());
    goal_handle->abort(result);
  } catch (const franka::NetworkException &network_exception) {
    RCLCPP_ERROR(this->get_logger(),
                 "Network exception thrown automatic error recovery %s",
                 network_exception.what());
    goal_handle->abort(result);
  }
}

void BaseInterface::publishJointStates() {
  while (rclcpp::ok()) {
    // If the sleep time is too short, say <5ms, readOnce may never return and
    // no joint states get published
    // std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!readOnce()) {
      continue;
    }

    auto js_msg = JointState();
    js_msg.header.stamp = this->get_clock()->now();
    js_msg.name.insert(js_msg.name.end(), joint_names_->begin(),
                       joint_names_->end());
    js_msg.position.insert(js_msg.position.end(), current_state_.q.begin(),
                           current_state_.q.end());
    js_msg.velocity.insert(js_msg.velocity.end(), current_state_.dq.begin(),
                           current_state_.dq.end());

    // For debugging
    // const auto tau_J_temp = current_state_.tau_J;
    // const auto col_temp = model_->coriolis(current_state_);
    // const auto gravity_temp = model_->gravity(current_state_);
    //
    // Eigen::Array<double, kDOF, 1> t(tau_J_temp.data());
    // Eigen::Array<double, kDOF, 1> c(col_temp.data());
    // Eigen::Array<double, kDOF, 1> g(gravity_temp.data());
    //
    // const auto tau_cmd = t - g - c;
    // msg.effort.insert(msg.effort.end(), tau_cmd.begin(), tau_cmd.end());

    // If the robot is not in joint torque control mode, tau_J_d will be all 0
    js_msg.effort.insert(js_msg.effort.end(), current_state_.tau_J.begin(),
                         current_state_.tau_J.end());
    joint_states_publisher_->publish(js_msg);

    auto pose_msg = PoseStamped();
    pose_msg.header.stamp = js_msg.header.stamp;
    pose_msg.header.frame_id = "base_link";

    auto pose_to_torso_msg = PoseStamped();
    pose_to_torso_msg.header.stamp = js_msg.header.stamp;
    pose_to_torso_msg.header.frame_id = arm_id_ + "Torso_Link";

    Eigen::Matrix4d m_ee_to_base, m_f_to_base;
    if (pose_frame_id_ == "kFlange") {
        Eigen::Matrix4d m_f_to_ee, m_ee_to_f;
        frankaPoseArrayToEigenMatrix(current_state_.F_T_EE, m_ee_to_f);
        getSE3Inverse(m_ee_to_f, m_f_to_ee);

        Eigen::Matrix4d m_ee_to_o;
        frankaPoseArrayToEigenMatrix(current_state_.O_T_EE, m_ee_to_o);
        Eigen::Matrix4d m_f_to_o = m_ee_to_o * m_f_to_ee;
        m_f_to_base = m_o_to_base * m_f_to_o;

        eigenMatrixToGeometryPose(m_f_to_base, pose_to_torso_msg.pose);
        eigenMatrixToGeometryPose(m_f_to_base, pose_msg.pose);

        // Transfer to torso link
        pose_to_torso_msg.pose.position.z -= 0.415;
        cartesian_pose_publisher_->publish(pose_msg);
        cartesian_pose_to_torso_publisher_->publish(pose_to_torso_msg);
    }
    else if (pose_frame_id_ == "kEndEffector") {
        Eigen::Matrix4d m_ee_to_o;
        frankaPoseArrayToEigenMatrix(current_state_.O_T_EE, m_ee_to_o);
        m_ee_to_base = m_o_to_base * m_ee_to_o;

        eigenMatrixToGeometryPose(m_ee_to_base, pose_to_torso_msg.pose);
        eigenMatrixToGeometryPose(m_ee_to_base, pose_msg.pose);

        //Transfer to torso link
        pose_to_torso_msg.pose.position.z -= 0.415;
        cartesian_pose_publisher_->publish(pose_msg);
        cartesian_pose_to_torso_publisher_->publish(pose_to_torso_msg);
    }
    else {
        RCLCPP_WARN(logger_, "Cartesian pose publisher is disabled due to no pose frame id");
    }
    // create flange pos marker with z-axis to publish
    Marker pos_marker;
    pos_marker.header.frame_id = pose_msg.header.frame_id;
    pos_marker.header.stamp = js_msg.header.stamp;
    pos_marker.type = Marker::SPHERE;
    pos_marker.action = Marker::ADD;

    pos_marker.pose = pose_msg.pose;
    pos_marker.pose.orientation.w = 1.0;

    pos_marker.scale.x = 0.05;
    pos_marker.scale.y = 0.05;
    pos_marker.scale.z = 0.05;

    pos_marker.color.r = 0.5;
    pos_marker.color.g = 0.0;
    pos_marker.color.b = 0.5;
    pos_marker.color.a = 1.0;

    cartesian_flange_pos_publisher->publish(pos_marker);

    Marker z_xis_marker;
    z_xis_marker.header.frame_id = pose_msg.header.frame_id;
    z_xis_marker.header.stamp = js_msg.header.stamp;
    z_xis_marker.type = Marker::ARROW;
    z_xis_marker.action = Marker::ADD;

    Point start_point = pose_msg.pose.position;
    Point end_point;
    Eigen::Vector3d z_axis(0,0,0.15);
    Eigen::Vector3d z_axis_in_base;
    if (pose_frame_id_ == "kEndEffector") {
        z_axis_in_base = m_ee_to_base.block<3,3>(0,0) * z_axis;
    }
    else if (pose_frame_id_ == "kFlange") {
        z_axis_in_base = m_f_to_base.block<3,3>(0,0) * z_axis;
    }

    end_point.x = z_axis_in_base.x() + start_point.x;
    end_point.y = z_axis_in_base.y() + start_point.y;
    end_point.z = z_axis_in_base.z() + start_point.z;

    z_xis_marker.points.push_back(start_point);
    z_xis_marker.points.push_back(end_point);

    z_xis_marker.scale.x = 0.02;
    z_xis_marker.scale.y = 0.04;
    z_xis_marker.scale.z = 0.0;

    z_xis_marker.color.r = 0.8;
    z_xis_marker.color.g = 0.0;
    z_xis_marker.color.b = 0.2;
    z_xis_marker.color.a = 1.0;

    cartesian_flange_z_axis_publisher->publish(z_xis_marker);

    rate_->sleep();
  }
}
void BaseInterface::publishExternalWrench() const {
  while (rclcpp::ok()) {
    /**
     * The following handles K_F_ext_hat_K, which represents the force/torque
     * exerted by the robot on the environment. It addresses:
     *
     * 1. Ground Noise Elimination: The raw measurement often includes a
     *    baseline noise that needs to be filtered out.
     * 2. Initial State Assumption: We assume the robot is not in contact with
     *    the environment when launched.
     * 3. Configuration Check: The function verifies if the current joint
     *    configuration matches the commanded configuration.
     * 4. Decay Application: If the configurations match (indicating no
     * external force), the raw K_F_ext_hat_K value is reduced by a decay
     * factor in each step to gradually minimize noise effects. The decay
     * value for each step is set as 0.01 through experiments. It makes the
     * wrench decline to 0 or increase to raw measurements in 100 steps, as
     * the publish rate is 10ms, so it equals giving the operator 1 sec to
     *    adjust, so the operator can catch up with the force change and avoid
     *    oscillation.
     */
    constexpr double decay_step = 0.01;
    double sensitivity = 0.01;
    if (*is_wrench_sensor_available_) {
      sensitivity = 0.005;
    }
    if (allClose(current_state_.q, current_state_.q_d, sensitivity)) {
      *external_wrench_decay_factor_ -= decay_step;
      if (*external_wrench_decay_factor_ < 0) {
        *external_wrench_decay_factor_ = 0;
      }
    } else {
      *external_wrench_decay_factor_ += decay_step;
      if (*external_wrench_decay_factor_ > 1.0) {
        *external_wrench_decay_factor_ = 1.0;
      }
    }

    if (*is_wrench_sensor_available_) {
      Eigen::VectorXd readings_compensated(6);
      Eigen::VectorXd readings_compensated_filtered(6);
      Eigen::VectorXd readings_to_link0(6);
      Eigen::VectorXd readings_to_base(6);
      Eigen::VectorXd readings_to_flange(6);
      Eigen::VectorXd readings_ee_to_link0(6);//Wrench that is equally transform to ee relative to link0 frame
      if (!sri_interface_->updateReadingsOnce()) {
          RCLCPP_WARN(logger_, "The F/T sensor updating reading failed.");
          continue;
      }

      auto w_sensor_msg_raw = WrenchStamped();
      w_sensor_msg_raw.header.stamp = this->now();
      w_sensor_msg_raw.header.frame_id = arm_id_ + "_link9";

      auto w_sensor_msg_filtered = WrenchStamped();
      w_sensor_msg_filtered.header.stamp = this->now();
      w_sensor_msg_filtered.header.frame_id = arm_id_ + "_link9";

      auto w_sensor_msg_to_world = WrenchStamped();
      w_sensor_msg_to_world.header.stamp = this->now();
      w_sensor_msg_to_world.header.frame_id = arm_id_ + "_link9";

      auto w_sensor_msg_to_link0 = WrenchStamped();
      w_sensor_msg_to_link0.header.stamp = this->now();
      w_sensor_msg_to_link0.header.frame_id = arm_id_ + "_link9";

      auto w_sensor_flange_wrench = WrenchStamped();
      w_sensor_flange_wrench.header.stamp = this->now();
      w_sensor_flange_wrench.header.frame_id = arm_id_ + "_link8";

      auto w_sensor_ee_wrench_to_link0 = WrenchStamped();
      w_sensor_ee_wrench_to_link0.header.stamp = this->now();
      w_sensor_ee_wrench_to_link0.header.frame_id = arm_id_ + "_hand_tcp";

      Eigen::Matrix4d o_to_ee;
      Eigen::Matrix4d f_to_ee;
      Eigen::Matrix4d ee_to_f;
      Eigen::Matrix4d f_to_s;
      Eigen::Matrix4d s_to_f;
      Eigen::Matrix4d o_to_s;
      Eigen::Matrix4d base_to_s;
      Eigen::Vector3d s_to_f_pos; //the position of flange relative to sensor frame
      Eigen::Matrix4d ee_to_s;
      Eigen::Matrix4d s_to_ee;
      Eigen::Vector3d s_to_ee_pos;

      frankaPoseArrayToEigenMatrix(current_state_.O_T_EE, o_to_ee);
      frankaPoseArrayToEigenMatrix(current_state_.F_T_EE, f_to_ee);
      getSE3Inverse(f_to_ee, ee_to_f);
      f_to_s = sri_interface_->getSensorToFlangeMatrix();
      getSE3Inverse(f_to_s, s_to_f);
      s_to_f_pos = s_to_f.block<3, 1>(0, 3);
      o_to_s = o_to_ee * ee_to_f * f_to_s;
      base_to_s = m_o_to_base * o_to_s;
      ee_to_s = ee_to_f * f_to_s;
      getSE3Inverse(ee_to_s, s_to_ee);
      s_to_ee_pos = s_to_ee.block<3, 1>(0, 3);

      const Eigen::Vector3d gravity(0, 0, -9.81);
      const auto gravity_in_ft_frame =
          base_to_s.block<3, 3>(0, 0).transpose() * gravity;

      sri_interface_->getCompensatedReadings(gravity_in_ft_frame, readings_compensated, false);
      sri_interface_->getCompensatedReadings(gravity_in_ft_frame, readings_compensated_filtered, true);

      w_sensor_msg_raw.wrench.force.x = readings_compensated(0);
      w_sensor_msg_raw.wrench.force.y = readings_compensated(1);
      w_sensor_msg_raw.wrench.force.z = readings_compensated(2);
      w_sensor_msg_raw.wrench.torque.x = readings_compensated(3);
      w_sensor_msg_raw.wrench.torque.y = readings_compensated(4);
      w_sensor_msg_raw.wrench.torque.z = readings_compensated(5);

      w_sensor_msg_filtered.wrench.force.x = readings_compensated_filtered(0);
      w_sensor_msg_filtered.wrench.force.y = readings_compensated_filtered(1);
      w_sensor_msg_filtered.wrench.force.z = readings_compensated_filtered(2);
      w_sensor_msg_filtered.wrench.torque.x = readings_compensated_filtered(3);
      w_sensor_msg_filtered.wrench.torque.y = readings_compensated_filtered(4);
      w_sensor_msg_filtered.wrench.torque.z = readings_compensated_filtered(5);

      Eigen::Matrix3d rotation_o_to_s = o_to_s.block<3, 3>(0, 0);
      Eigen::Matrix3d rotation_base_to_s = base_to_s.block<3, 3>(0, 0);
      Eigen::Matrix3d rotation_flange_to_s = f_to_s.block<3, 3>(0, 0);
      Eigen::Matrix3d rotation_ee_to_s = ee_to_s.block<3, 3>(0, 0);
      Eigen::Matrix3d rotation_o_to_ee = o_to_ee.block<3, 3>(0, 0);

      readings_to_link0.head(3) = rotation_o_to_s * readings_compensated_filtered.head(3);
      readings_to_link0.tail(3) = rotation_o_to_s * readings_compensated_filtered.tail(3);
      readings_to_base.head(3) = rotation_base_to_s * readings_compensated_filtered.head(3);
      readings_to_base.tail(3) = rotation_base_to_s * readings_compensated_filtered.tail(3);
      readings_to_flange.head(3) = rotation_flange_to_s * readings_compensated_filtered.head(3);
      readings_to_flange.tail(3) = readings_compensated_filtered.tail(3);
      readings_ee_to_link0.head(3) = rotation_o_to_s * readings_compensated_filtered.head(3);
      readings_ee_to_link0.tail(3) = readings_compensated_filtered.tail(3);

      w_sensor_msg_to_link0.wrench.force.x = readings_to_link0(0);
      w_sensor_msg_to_link0.wrench.force.y = readings_to_link0(1);
      w_sensor_msg_to_link0.wrench.force.z = readings_to_link0(2);
      w_sensor_msg_to_link0.wrench.torque.x = readings_to_link0(3);
      w_sensor_msg_to_link0.wrench.torque.y = readings_to_link0(4);
      w_sensor_msg_to_link0.wrench.torque.z = readings_to_link0(5);

      w_sensor_msg_to_world.wrench.force.x = readings_to_base(0);
      w_sensor_msg_to_world.wrench.force.y = readings_to_base(1);
      w_sensor_msg_to_world.wrench.force.z = readings_to_base(2);
      w_sensor_msg_to_world.wrench.torque.x = readings_to_base(3);
      w_sensor_msg_to_world.wrench.torque.y = readings_to_base(4);
      w_sensor_msg_to_world.wrench.torque.z = readings_to_base(5);

      w_sensor_flange_wrench.wrench.force.x = readings_to_flange(0) * *external_wrench_decay_factor_;
      w_sensor_flange_wrench.wrench.force.y = readings_to_flange(1) * *external_wrench_decay_factor_;
      w_sensor_flange_wrench.wrench.force.z = readings_to_flange(2) * *external_wrench_decay_factor_;
      //Calculate the torque relative to the flange using the torque translation theorem.
      readings_to_flange(3) = *external_wrench_decay_factor_ * (readings_to_flange(3)
              + readings_compensated_filtered(1) * s_to_f_pos[2] - readings_compensated_filtered(2) * s_to_f_pos[1]);
      readings_to_flange(4) = *external_wrench_decay_factor_ * (readings_to_flange(4)
              - readings_compensated_filtered(0) * s_to_f_pos[2] + readings_compensated_filtered(2) * s_to_f_pos[0]);
      readings_to_flange(5) = *external_wrench_decay_factor_ * (readings_to_flange(5)
              + readings_compensated_filtered(0) * s_to_f_pos[1] - readings_compensated_filtered(1) * s_to_f_pos[0]);
      readings_to_flange.tail(3) = rotation_flange_to_s * readings_to_flange.tail(3);
      w_sensor_flange_wrench.wrench.torque.x = readings_to_flange(3);
      w_sensor_flange_wrench.wrench.torque.y = readings_to_flange(4);
      w_sensor_flange_wrench.wrench.torque.z = readings_to_flange(5);

      w_sensor_ee_wrench_to_link0.wrench.force.x = readings_ee_to_link0(0);
      w_sensor_ee_wrench_to_link0.wrench.force.y = readings_ee_to_link0(1);
      w_sensor_ee_wrench_to_link0.wrench.force.z = readings_ee_to_link0(2);
      //Calculate the torque relative to the ee (tcp) using the torque translation theorem.
      readings_ee_to_link0(3) = (readings_ee_to_link0(3)
                           + readings_compensated_filtered(1) * s_to_ee_pos[2]
                           - readings_compensated_filtered(2) * s_to_ee_pos[1]);
      readings_ee_to_link0(4) = (readings_ee_to_link0(4)
                           - readings_compensated_filtered(0) * s_to_ee_pos[2]
                           + readings_compensated_filtered(2) * s_to_ee_pos[0]);
      readings_ee_to_link0(5) = (readings_ee_to_link0(5)
                           + readings_compensated_filtered(0) * s_to_ee_pos[1]
                           - readings_compensated_filtered(1) * s_to_ee_pos[0]);
      readings_ee_to_link0.tail(3) = rotation_o_to_ee * rotation_ee_to_s * readings_ee_to_link0.tail(3);
      w_sensor_ee_wrench_to_link0.wrench.torque.x = readings_ee_to_link0(3);
      w_sensor_ee_wrench_to_link0.wrench.torque.y = readings_ee_to_link0(4);
      w_sensor_ee_wrench_to_link0.wrench.torque.z = readings_ee_to_link0(5);
    //The wrench compensated without filtering from sensor
      sensor_wrench_raw_publisher_->publish(w_sensor_msg_raw);
    //The wrench compensated and filtered from sensor
      sensor_wrench_filtered_publisher_->publish(w_sensor_msg_filtered);
    //The wrench compensated and filtered, then transform to link0 frame from sensor
      sensor_wrench_to_link0_publisher_->publish(w_sensor_msg_to_link0);
    //The wrench compensated and filtered, then transform to world frame from sensor
      sensor_wrench_to_world_publisher_->publish(w_sensor_msg_to_world);
    //The wrench compensated and filtered, then transform to flange frame from sensor in equivalent way
      sensor_flange_wrench_publisher_->publish(w_sensor_flange_wrench);
    //The wrench compensated and filtered, then transform to ee frame from sensor in equivalent way
      sensor_ee_wrench_to_link0_publisher_->publish(w_sensor_ee_wrench_to_link0);
    } else {
      // Publish the wrench (in flange frame) exerted to the robot by the env
      auto w_msg = WrenchStamped();
      w_msg.header.stamp = this->now();
      w_msg.header.frame_id = arm_id_ + "_link8";

      auto w_msg_raw = WrenchStamped();
      w_msg_raw.header.stamp = this->now();
      w_msg_raw.header.frame_id = arm_id_ + "_link8";

      auto w_msg_to_world = WrenchStamped();
      w_msg_to_world.header.stamp = this->now();
      w_msg_to_world.header.frame_id = "_link8";

      auto w_msg_to_link0 = WrenchStamped();
      w_msg_to_link0.header.stamp = this->now();
      w_msg_to_link0.header.frame_id = arm_id_ + "_link8";

      auto w_msg_ee_to_link0 = WrenchStamped();
      w_msg_ee_to_link0.header.stamp = this->now();
      w_msg_ee_to_link0.header.frame_id = arm_id_ + "_hand_tcp";

      w_msg.wrench.force.x =
          -current_state_.K_F_ext_hat_K.at(0) * *external_wrench_decay_factor_;
      w_msg.wrench.force.y =
          -current_state_.K_F_ext_hat_K.at(1) * *external_wrench_decay_factor_;
      w_msg.wrench.force.z =
          -current_state_.K_F_ext_hat_K.at(2) * *external_wrench_decay_factor_;
      w_msg.wrench.torque.x =
          -current_state_.K_F_ext_hat_K.at(3) * *external_wrench_decay_factor_;
      w_msg.wrench.torque.y =
          -current_state_.K_F_ext_hat_K.at(4) * *external_wrench_decay_factor_;
      w_msg.wrench.torque.z =
          -current_state_.K_F_ext_hat_K.at(5) * *external_wrench_decay_factor_;

      w_msg_raw.wrench.force.x = -current_state_.K_F_ext_hat_K.at(0);
      w_msg_raw.wrench.force.y = -current_state_.K_F_ext_hat_K.at(1);
      w_msg_raw.wrench.force.z = -current_state_.K_F_ext_hat_K.at(2);
      w_msg_raw.wrench.torque.x = -current_state_.K_F_ext_hat_K.at(3);
      w_msg_raw.wrench.torque.y = -current_state_.K_F_ext_hat_K.at(4);
      w_msg_raw.wrench.torque.z = -current_state_.K_F_ext_hat_K.at(5);

      // Transform to world frame
      Eigen::VectorXd wrench_F_ext_hat_K(6);
      wrench_F_ext_hat_K[0] = current_state_.K_F_ext_hat_K.at(0);
      wrench_F_ext_hat_K[1] = current_state_.K_F_ext_hat_K.at(1);
      wrench_F_ext_hat_K[2] = current_state_.K_F_ext_hat_K.at(2);
      wrench_F_ext_hat_K[3] = current_state_.K_F_ext_hat_K.at(3);
      wrench_F_ext_hat_K[4] = current_state_.K_F_ext_hat_K.at(4);
      wrench_F_ext_hat_K[5] = current_state_.K_F_ext_hat_K.at(5);
      Eigen::Matrix4d f_to_ee;
      Eigen::Matrix4d ee_to_f;
      Eigen::Matrix4d o_to_ee;
      frankaPoseArrayToEigenMatrix(current_state_.F_T_EE, f_to_ee);
      frankaPoseArrayToEigenMatrix(current_state_.O_T_EE, o_to_ee);
      getSE3Inverse(f_to_ee, ee_to_f);
      Eigen::Matrix4d o_to_f = o_to_ee * ee_to_f;
      Eigen::Matrix4d base_to_f = m_o_to_base * o_to_f;
      Eigen::Matrix3d rotation_o_to_f = o_to_f.block(0, 0, 3, 3);
      Eigen::Matrix3d rotation_base_to_f = base_to_f.block(0, 0, 3, 3);
      Eigen::VectorXd wrench_to_world(6);
      Eigen::VectorXd wrench_to_link0(6);
      wrench_to_link0.head(3) = rotation_o_to_f * wrench_F_ext_hat_K.head(3);
      wrench_to_link0.tail(3) = rotation_o_to_f * wrench_F_ext_hat_K.tail(3);
      wrench_to_world.head(3) = rotation_base_to_f * wrench_F_ext_hat_K.head(3);
      wrench_to_world.tail(3) = rotation_base_to_f * wrench_F_ext_hat_K.tail(3);
      w_msg_to_world.wrench.force.x = wrench_to_world[0];
      w_msg_to_world.wrench.force.y = wrench_to_world[1];
      w_msg_to_world.wrench.force.z = wrench_to_world[2];
      w_msg_to_world.wrench.torque.x = wrench_to_world[3];
      w_msg_to_world.wrench.torque.y = wrench_to_world[4];
      w_msg_to_world.wrench.torque.z = wrench_to_world[5];
      w_msg_to_link0.wrench.force.x = wrench_to_link0[0];
      w_msg_to_link0.wrench.force.y = wrench_to_link0[1];
      w_msg_to_link0.wrench.force.z = wrench_to_link0[2];
      w_msg_to_link0.wrench.torque.x = wrench_to_link0[3];
      w_msg_to_link0.wrench.torque.y = wrench_to_link0[4];
      w_msg_to_link0.wrench.torque.z = wrench_to_link0[5];

      //Calculate the torque relative to the ee (tcp) using the torque translation theorem.
      Eigen::VectorXd flange_decayed_wrench;
      Eigen::VectorXd ee_decayed_wrench;
      Eigen::Matrix3d rotation_ee_to_f;
      Eigen::Vector3d f_to_ee_pose;
      rotation_ee_to_f = ee_to_f.block<3, 3>(0, 0);
      f_to_ee_pose = f_to_ee.block<3, 1>(0, 3);
      flange_decayed_wrench.resize(6);
      ee_decayed_wrench.resize(6);
//      flange_decayed_wrench[0] = -current_state_.K_F_ext_hat_K.at(0) * *external_wrench_decay_factor_;
//      flange_decayed_wrench[1] = -current_state_.K_F_ext_hat_K.at(1) * *external_wrench_decay_factor_;
//      flange_decayed_wrench[2] = -current_state_.K_F_ext_hat_K.at(2) * *external_wrench_decay_factor_;
//      flange_decayed_wrench[3] = -current_state_.K_F_ext_hat_K.at(3) * *external_wrench_decay_factor_;
//      flange_decayed_wrench[4] = -current_state_.K_F_ext_hat_K.at(4) * *external_wrench_decay_factor_;
//      flange_decayed_wrench[5] = -current_state_.K_F_ext_hat_K.at(5) * *external_wrench_decay_factor_;
        flange_decayed_wrench[0] = current_state_.K_F_ext_hat_K.at(0);
        flange_decayed_wrench[1] = current_state_.K_F_ext_hat_K.at(1);
        flange_decayed_wrench[2] = current_state_.K_F_ext_hat_K.at(2);
        flange_decayed_wrench[3] = current_state_.K_F_ext_hat_K.at(3);
        flange_decayed_wrench[4] = current_state_.K_F_ext_hat_K.at(4);
        flange_decayed_wrench[5] = current_state_.K_F_ext_hat_K.at(5);
      ee_decayed_wrench.head(3) = rotation_o_to_f * flange_decayed_wrench.head(3);
      ee_decayed_wrench[3] = flange_decayed_wrench[3] + f_to_ee_pose[2] * flange_decayed_wrench[1]
              - f_to_ee_pose[1] * flange_decayed_wrench[2];
      ee_decayed_wrench[4] = flange_decayed_wrench[4] + f_to_ee_pose[0] * flange_decayed_wrench[2]
                             - f_to_ee_pose[2] * flange_decayed_wrench[0];
      ee_decayed_wrench[5] = flange_decayed_wrench[5] + f_to_ee_pose[1] * flange_decayed_wrench[0]
                             - f_to_ee_pose[0] * flange_decayed_wrench[1];
      ee_decayed_wrench.tail(3) = rotation_o_to_f * ee_decayed_wrench.tail(3);
      w_msg_ee_to_link0.wrench.force.x = ee_decayed_wrench[0];
      w_msg_ee_to_link0.wrench.force.y = ee_decayed_wrench[1];
      w_msg_ee_to_link0.wrench.force.z = ee_decayed_wrench[2];
      w_msg_ee_to_link0.wrench.torque.x = ee_decayed_wrench[3];
      w_msg_ee_to_link0.wrench.torque.y = ee_decayed_wrench[4];
      w_msg_ee_to_link0.wrench.torque.z = ee_decayed_wrench[5];

      external_wrench_publisher_->publish(w_msg);
      external_raw_wrench_publisher_->publish(w_msg_raw);
      external_wrench_to_world_publisher_->publish(w_msg_to_world);
      external_wrench_to_link0_publisher_->publish(w_msg_to_link0);
      external_ee_wrench_to_link0_publisher_->publish(w_msg_ee_to_link0);
    }
    rate_->sleep();
  }
}

void BaseInterface::setIntuitiveJointStiffnessCb(
    const SetIntuitiveJointStiffness::Request::SharedPtr &request,
    const SetIntuitiveJointStiffness::Response::SharedPtr &response) {
  franka_msgs::srv::SetJointStiffness::Request::SharedPtr joint_stiffness;
  if (request->mode == SetIntuitiveJointStiffness::Request::NORMAL) {
    joint_stiffness = getDefaultJointStiffnessRequest();
    response->result_msg = "Normal joint stiffness mode set";
  } else if (request->mode == SetIntuitiveJointStiffness::Request::HARD) {
    joint_stiffness = getHighJointStiffnessRequest();
    response->result_msg = "Hard joint stiffness mode set";
  } else {
    joint_stiffness = getLowJointStiffnessRequest();
    response->result_msg = "Soft joint stiffness mode set";
  }

  setJointStiffness(joint_stiffness);
  response->result_status =
      minder1_msgs::srv::SetIntuitiveJointStiffness::Response::SUCCEEDED;
}

//////////////////////////////////////////////////////////////////////////////

JointPositionsInterface::JointPositionsInterface() {
  cancel_action_flag_ = std::make_shared<bool>(false);
  pause_action_flag_ = std::make_shared<bool>(false);

  execute_joint_positions_action_server_ =
      rclcpp_action::create_server<minder1_msgs::action::ExecuteJointPositions>(
          this, "~/execute/joint/positions",
          [](auto /*uuid*/, auto /*goal*/) {
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [this](const auto & /*goal_handle*/) {
            *cancel_action_flag_ = true;
            return rclcpp_action::CancelResponse::ACCEPT;
          },
          [this](const auto &goal_handle) {
            *cancel_action_flag_ = false;
            executeJointPositionsAction(goal_handle);
          });
  RCLCPP_INFO(logger_,
              "Joint Positions Action Server: Started and ready for requests.");

  execute_joint_waypoints_action_server_ =
      rclcpp_action::create_server<minder1_msgs::action::ExecuteJointWaypoints>(
          this, "~/execute/joint/waypoints",
          [](auto /*uuid*/, auto /*goal*/) {
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [this](const auto & /*goal_handle*/) {
            *cancel_action_flag_ = true;
            return rclcpp_action::CancelResponse::ACCEPT;
          },
          [this](const auto &goal_handle) {
            *cancel_action_flag_ = false;
            executeJointWaypointsAction(goal_handle);
          });
  RCLCPP_INFO(logger_,
              "Joint Waypoints Action Server: Started and ready for requests.");

  joint_commands_subscriber_ = this->create_subscription<JointState>(
      "~/joint_commands", 10,
      [this](const JointState &msg) { jointCommandsCb(msg); });

  relative_transform_commands_subscriber_ =
      this->create_subscription<TransformStamped>(
          "~/relative_transform_commands", 10,
          [this](const TransformStamped &msg) {
            relativeTransformCommandsCb(msg);
          });

  control_action_callback_group_ =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  auto subscription_options = rclcpp::SubscriptionOptions();
  subscription_options.callback_group = control_action_callback_group_;

  cancel_action_subscriber_ = this->create_subscription<std_msgs::msg::Empty>(
      "/cancel_arm_actions", 10,
      [this](const std_msgs::msg::Empty &msg) { *cancel_action_flag_ = true; },
      subscription_options);

  pause_action_subscriber_ = this->create_subscription<std_msgs::msg::Bool>(
      "/pause_resume_arm_actions", 10,
      [this](const std_msgs::msg::Bool &msg) {
        *pause_action_flag_ = msg.data;
      },
      subscription_options);

  set_joint_discount_factors_service_ =
      this->create_service<SetJointDiscountFactors>(
          "~/set_joint_discount_factors",
          [this](const SetJointDiscountFactors::Request::SharedPtr &req,
                 const SetJointDiscountFactors::Response::SharedPtr &resp) {
            setJointDiscountFactorsCb(req, resp);
          });

  set_intuitive_joint_discount_factors_service_ =
      this->create_service<SetIntuitiveJointDiscountFactors>(
          "~/set_intuitive_joint_discount_factors",
          [this](
              const SetIntuitiveJointDiscountFactors::Request::SharedPtr &req,
              const SetIntuitiveJointDiscountFactors::Response::SharedPtr
                  &resp) { setIntuitiveJointDiscountFactorsCb(req, resp); });
}

void JointPositionsInterface::initializeGenerator() {
  generator_ = std::make_shared<JointPositionsMotionGenerator>(
      robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_);
  RCLCPP_INFO(logger_, "⚓ Joint positions motion generator initialized");
}

void JointPositionsInterface::control() {
  while (rclcpp::ok()) {
    if (!generator_->control()) {
      break;
    }
  }
}

bool JointPositionsInterface::readOnce() {
  return generator_->getCurrentState(current_state_);
}

void JointPositionsInterface::jointCommandsCb(const JointState &msg) const {
  std::array<double, kDOF> joint_position_cmds{};
  std::copy(msg.position.cbegin(), msg.position.cend(),
            joint_position_cmds.begin());

  /** Giving velocity cmds can cause velocity discontinuity issue,
   * in most situations a 100Hz position only command is enough for a
   * smooth move regulated by Ruckig. */
  // std::array<double, kDOF> joint_velocity_cmds{};
  // joint_velocity_cmds.fill(0.);
  // if (msg.velocity.size() == kDOF) {
  //   std::copy(msg.velocity.cbegin(), msg.velocity.cend(),
  //             joint_velocity_cmds.begin());
  // }
  generator_->setTargetState(joint_position_cmds);
}

void JointPositionsInterface::relativeTransformCommandsCb(
    const TransformStamped &msg) {
  if (!drake_interface_) {
    RCLCPP_WARN_ONCE(logger_, "Drake was not initialized (show only once)");
    return;
  }

  if (!relative_transform_anchor_) {
    Eigen::Matrix4d o_T_eec;
    frankaPoseArrayToEigenMatrix(current_state_.O_T_EE, o_T_eec);
    // On initialization, O_T_EE can be all zeros
    if (!isLegalTransform(o_T_eec)) {
      return;
    }
    relative_transform_anchor_ = std::make_shared<Eigen::Matrix4d>(o_T_eec);
  }

  Eigen::Matrix4d lc_T_lg, o_T_eeg;
  geometryTransformToEigenMatrix(msg.transform, lc_T_lg);
  localTransformToGlobalPose(*relative_transform_anchor_, lc_T_lg, o_T_eeg);

  Pose target_pose;
  eigenMatrixToGeometryPose(o_T_eeg, target_pose);

  JointState current_temp;
  current_temp.position.resize(kDOF);
  std::copy(current_state_.q.cbegin(), current_state_.q.cend(),
            current_temp.position.begin());

  std::string base_frame = arm_id_ + "_link0";
  std::string ee_frame = arm_id_ + "_hand_tcp";

  JointState target_temp;
  std::array<double, kDOF> joint_position_cmds{};
  if (drake_interface_->solveIK(target_pose, current_temp, base_frame, ee_frame,
                                target_temp)) {
    std::copy(target_temp.position.cbegin(), target_temp.position.cend(),
              joint_position_cmds.begin());
    generator_->setTargetState(joint_position_cmds);
  } else {
    std::array<double, 16> target_array_temp{};
    eigenMatrixToFrankaPoseArray(o_T_eeg, target_array_temp);
    if (caseConsistentIK(target_array_temp, current_state_.q.back(),
                         current_state_.q, joint_position_cmds)) {
      generator_->setTargetState(joint_position_cmds);
      return;
    }
    RCLCPP_WARN_STREAM_THROTTLE(
        logger_, *this->get_clock(), 1000,
        "Failed to solve IK for target pose\n"
            << o_T_eeg.matrix() << "\n"
            << current_state_.q[0] << " " << current_state_.q[1] << " "
            << current_state_.q[2] << " " << current_state_.q[3] << " "
            << current_state_.q[4] << " " << current_state_.q[5] << " "
            << current_state_.q[6] << "\nAnalytical IK results\n"
            << joint_position_cmds[0] << " " << joint_position_cmds[1] << " "
            << joint_position_cmds[2] << " " << joint_position_cmds[3] << " "
            << joint_position_cmds[4] << " " << joint_position_cmds[5] << " "
            << joint_position_cmds[6]);
  }
}

bool JointPositionsInterface::waitUntilFinished(
    const std::array<double, kDOF> &joint_position_commands,
    const double &tolerance, const double &timeout) {
  const auto start_time = this->now();
  std::array<double, kDOF> tolerance_array{};
  std::fill(tolerance_array.begin(), tolerance_array.end(), tolerance);

  while (rclcpp::ok()) {
    readOnce();

    if (*cancel_action_flag_) {
      generator_->setTargetState(current_state_.q);
      *cancel_action_flag_ = false;
      RCLCPP_INFO(logger_, "🚫 Wait until finish canceled");
      return false;
    }

    // Check if current positions are close to target positions
    std::vector<int> violated_i;
    std::array<double, kDOF> residual{};

    const bool reached = allClose<std::array<double, kDOF>>(
        current_state_.q, joint_position_commands, violated_i, residual,
        tolerance_array);

    if (reached) {
      RCLCPP_INFO(logger_, "🏁 Executes joint position commands succeeded");
      return true;
    }

    // If the robot cannot meet the joint position command in 10s, we believe
    // the robot is blocked. In other words, any p2p motion should be finished
    // in 10s, which is reasonable for FR3
    if ((this->now() - start_time).seconds() > timeout) {
      RCLCPP_WARN(
          logger_,
          "❌ Executing joint position commands failed (timeout=%.1fs).",
          timeout);
      logArrayLike(logger_, tolerance_array);
      logArrayLike(logger_, residual, violated_i);
      return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  RCLCPP_WARN(logger_,
              "✋ Waiting for joint position commands executing terminated.");
  return false;
}

auto JointPositionsInterface::executeJointPositionsAction(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<
        minder1_msgs::action::ExecuteJointPositions>> &goal_handle) -> void {
  RCLCPP_INFO(logger_, "🔔 Got joint positions action call");
  const auto result =
      std::make_shared<minder1_msgs::action::ExecuteJointPositions::Result>();

  try {
    if (!readOnce()) {
      goal_handle->abort(result);
      return;
    }

    const auto goal = goal_handle->get_goal();
    std::array<double, kDOF> joint_position_commands{};
    if (goal->goal_positions.size() != kDOF) {
      RCLCPP_ERROR(logger_, "Goal positions array size is %lu (should be %i)",
                   goal->goal_positions.size(), kDOF);
      goal_handle->abort(result);
      return;
    }
    if (goal->goal_type ==
        minder1_msgs::action::ExecuteJointPositions::Goal::ABSOLUTE) {
      std::copy(goal->goal_positions.begin(), goal->goal_positions.end(),
                joint_position_commands.begin());
    } else if (goal->goal_type ==
               minder1_msgs::action::ExecuteJointPositions::Goal::RELATIVE) {
      std::copy(current_state_.q_d.begin(), current_state_.q_d.end(),
                joint_position_commands.begin());
      for (int i = 0; i < kDOF; i++) {
        joint_position_commands.at(i) += goal->goal_positions.at(i);
      }
    } else if (goal->goal_type ==
               minder1_msgs::action::ExecuteJointPositions::Goal::HOME) {
        if (arm_id_.find("right") != std::string::npos) {
            joint_position_commands = {0.112205, -0.208945, -0.00298256, -1.81346, -0.61992, 2.35145, 1.83093};
        }
        else if (arm_id_.find("left") != std::string::npos) {
            joint_position_commands = {0.261302, -0.227845, -0.340666, -1.90779, 0.66526, 2.40271, -0.229082};
        }
        else RCLCPP_ERROR(logger_, "Cannot recognize arm_id, HOME goal will not be executed.");
    } else {
      RCLCPP_ERROR(logger_, "Goal type error");
      goal_handle->abort(result);
      return;
    }

    generator_->setTargetState(joint_position_commands);

    double tolerance = goal->tolerance;
    if (tolerance == 0) {
      tolerance =
          minder1_msgs::action::ExecuteJointPositions::Goal::DEFAULT_TOL;
    }
    if (waitUntilFinished(joint_position_commands, tolerance)) {
      goal_handle->succeed(result);
    } else {
      goal_handle->abort(result);
    }
  } catch (const franka::CommandException &command_exception) {
    RCLCPP_ERROR(
        logger_,
        "Command exception thrown during executing joint position commands %s",
        command_exception.what());
    goal_handle->abort(result);
  } catch (const franka::NetworkException &network_exception) {
    RCLCPP_ERROR(logger_, "Network exception thrown %s",
                 network_exception.what());
    goal_handle->abort(result);
  }
}

auto JointPositionsInterface::executeJointWaypointsAction(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<
        minder1_msgs::action::ExecuteJointWaypoints>> &goal_handle) -> void {
  RCLCPP_INFO(logger_, "🔔 Got joint waypoints action call");

  const auto result =
      std::make_shared<minder1_msgs::action::ExecuteJointWaypoints::Result>();

  try {
    if (!readOnce()) {
      RCLCPP_WARN(logger_, "Aborted due to read failed");
      goal_handle->abort(result);
      return;
    }
    const auto goal = goal_handle->get_goal();
    if (goal->trajectory.joint_names.size() != kDOF) {
      RCLCPP_ERROR(logger_, "Joint names array size is %lu (should be %i)",
                   goal->trajectory.joint_names.size(), kDOF);
      goal_handle->abort(result);
      return;
    }

    double tolerance = goal->tolerance;
    if (tolerance == 0) {
      tolerance =
          minder1_msgs::action::ExecuteJointWaypoints::Goal::DEFAULT_TOL;
    }

    JointTrajectory trajectory_cmd;
    trajectory_cmd.header = goal->trajectory.header;
    trajectory_cmd.joint_names = goal->trajectory.joint_names;

    // Add the current joint states as the first trajectory point
    if (rclcpp::Duration(goal->trajectory.points.begin()->time_from_start)
            .seconds() > 0) {
      trajectory_msgs::msg::JointTrajectoryPoint point;
      point.positions =
          std::vector(current_state_.q.begin(), current_state_.q.end());
      point.time_from_start = rclcpp::Duration::from_seconds(0);
      trajectory_cmd.points.push_back(point);
    }

    for (const auto &point : goal->trajectory.points) {
      trajectory_cmd.points.push_back(point);
    }

    if (drake_interface_ != nullptr) {
      JointTrajectory dense_trajectory_cmd;
      drake_interface_->generateDenseJointTrajectory(
          trajectory_cmd, dense_trajectory_cmd, goal->allow_optimization);
      trajectory_cmd = dense_trajectory_cmd;
    } else {
      RCLCPP_WARN(
          logger_,
          "No Drake interface found, trajectory command will work as it is");
    }

    displayJointTrajectoryInRViz(trajectory_cmd);
    if (goal->visualize_only) {
      goal_handle->succeed(result);
      RCLCPP_INFO(logger_,
                  "📈 Joint trajectory planned and cloud be visualized with "
                  "/%s/control_interface/display_trajectory",
                  arm_id_.c_str());
      return;
    }

    for (size_t i = 0; i < trajectory_cmd.points.size(); ++i) {
      if (*cancel_action_flag_) {
        generator_->setTargetState(current_state_.q);
        goal_handle->abort(result);
        RCLCPP_INFO(logger_, "🚫 Execute joint waypoints action canceled");
        *cancel_action_flag_ = false;
        return;
      }

      if (*pause_action_flag_) {
        while (*pause_action_flag_) {
          RCLCPP_INFO(
              logger_,
              "🤚 Execute joint waypoints action serve is in pausing ...");
          std::this_thread::sleep_for(100ms);
        }
      }

      auto point = trajectory_cmd.points.at(i);
      if (point.positions.size() != kDOF) {
        RCLCPP_ERROR(logger_,
                     "Trajectory point positions size is %lu (should be %i)",
                     point.positions.size(), kDOF);
        goal_handle->abort(result);
        return;
      }

      double interval;
      if (i == 0) {
        interval = rclcpp::Duration(point.time_from_start).seconds();
      } else {
        interval =
            rclcpp::Duration(point.time_from_start).seconds() -
            rclcpp::Duration(trajectory_cmd.points.at(i - 1).time_from_start)
                .seconds();
      }
      if (interval < 0) {
        RCLCPP_WARN(logger_, "❌ Time interval < 0s is not supported");
        goal_handle->abort(result);
        return;
      }

      std::array<double, kDOF> joint_position_commands{};
      std::copy(point.positions.cbegin(), point.positions.cend(),
                joint_position_commands.begin());

      std::array<double, kDOF> joint_velocity_commands{};
      joint_velocity_commands.fill(0.);
      if (point.velocities.size() == kDOF) {
        std::copy(point.velocities.cbegin(), point.velocities.cend(),
                  joint_velocity_commands.begin());
      }

      generator_->setTargetState(joint_position_commands,
                                 joint_velocity_commands);

      std::this_thread::sleep_for(std::chrono::duration<double>(interval));
    }

    std::array<double, kDOF> final_position_commands{};
    std::copy(trajectory_cmd.points.back().positions.cbegin(),
              trajectory_cmd.points.back().positions.cend(),
              final_position_commands.begin());
    if (waitUntilFinished(final_position_commands, tolerance)) {
      goal_handle->succeed(result);
    } else {
      goal_handle->abort(result);
    }
  } catch (const franka::CommandException &command_exception) {
    RCLCPP_ERROR(
        logger_,
        "Command exception thrown during executing joint waypoint commands %s",
        command_exception.what());
    goal_handle->abort(result);
  } catch (const franka::NetworkException &network_exception) {
    RCLCPP_ERROR(logger_, "Network exception thrown %s",
                 network_exception.what());
    goal_handle->abort(result);
  }
}

void JointPositionsInterface::setJointDiscountFactorsCb(
    const minder1_msgs::srv::SetJointDiscountFactors::Request::SharedPtr
        &request,
    const minder1_msgs::srv::SetJointDiscountFactors::Response::SharedPtr
        &response) const {
  if (generator_->setJointDiscountFactors(request->max_velocity_discounts,
                                          request->max_acceleration_discounts,
                                          request->max_jerk_discounts)) {
    response->result_status =
        minder1_msgs::srv::SetJointDiscountFactors::Response::SUCCEEDED;
  } else {
    response->result_status =
        minder1_msgs::srv::SetJointDiscountFactors::Response::FAILED;
    response->result_msg = "Failed for motion generator";
  }

  if (drake_interface_) {
    std::vector<double> max_velocity_discounts;
    max_velocity_discounts.insert(max_velocity_discounts.end(),
                                  request->max_velocity_discounts.begin(),
                                  request->max_velocity_discounts.end());
    drake_interface_->setJointVelocityDiscountFactors(max_velocity_discounts);
  }
}

void JointPositionsInterface::setIntuitiveJointDiscountFactorsCb(
    const SetIntuitiveJointDiscountFactors::Request::SharedPtr &request,
    const SetIntuitiveJointDiscountFactors::Response::SharedPtr &response)
    const {
  std::array<double, 7> max_velocity_discounts{};
  std::array<double, 7> max_acceleration_discounts{};
  std::array<double, 7> max_jerk_discounts{};

  if (request->mode == SetIntuitiveJointDiscountFactors::Request::NORMAL) {
    max_velocity_discounts = normal_vel_discounts_;
    max_acceleration_discounts = normal_acc_discounts_;
    max_jerk_discounts = normal_jerk_discounts_;
    response->result_msg = "Normal mode set";
  } else if (request->mode ==
             SetIntuitiveJointDiscountFactors::Request::ACCURATE) {
    max_velocity_discounts = slow_vel_discounts_;
    max_acceleration_discounts = slow_acc_discounts_;
    max_jerk_discounts = slow_jerk_discounts_;
    response->result_msg = "Accurate mode set";
  } else {
    max_velocity_discounts = fast_vel_discounts_;
    max_acceleration_discounts = fast_acc_discounts_;
    max_jerk_discounts = fast_jerk_discounts_;
    response->result_msg = "Fast mode set";
  }

  if (generator_->setJointDiscountFactors(max_velocity_discounts,
                                          max_acceleration_discounts,
                                          max_jerk_discounts)) {
    response->result_status =
        SetIntuitiveJointDiscountFactors::Response::SUCCEEDED;
  } else {
    response->result_status =
        SetIntuitiveJointDiscountFactors::Response::FAILED;
    response->result_msg = "Failed to set discounts for motion generator";
    return;
  }

  if (drake_interface_) {
    std::vector<double> mvd;
    mvd.insert(mvd.end(), max_velocity_discounts.begin(),
               max_velocity_discounts.end());
    drake_interface_->setJointVelocityDiscountFactors(mvd);
  }
}

//////////////////////////////////////////////////////////////////////////////

void JointVelocitiesInterface::initializeGenerator() {
  generator_ = std::make_shared<JointVelocitiesMotionGenerator>(
      robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_);
  RCLCPP_INFO(logger_, "⚓ Joint velocities motion generator initialized");
}

void JointVelocitiesInterface::control() { generator_->control(); }

bool JointVelocitiesInterface::readOnce() {
  return generator_->getCurrentState(current_state_);
}

void JointVelocitiesInterface::jointCommandsCb(const JointState &msg) const {
  std::array<double, kDOF> joint_position_cmds{};
  std::copy(msg.position.cbegin(), msg.position.cend(),
            joint_position_cmds.begin());

  generator_->setTargetState(joint_position_cmds);
}

void JointVelocitiesInterface::setJointDiscountFactorsCb(
    const minder1_msgs::srv::SetJointDiscountFactors::Request::SharedPtr
        &request,
    const minder1_msgs::srv::SetJointDiscountFactors::Response::SharedPtr
        &response) const {
  if (generator_->setJointDiscountFactors(request->max_velocity_discounts,
                                          request->max_acceleration_discounts,
                                          request->max_jerk_discounts)) {
    response->result_status =
        minder1_msgs::srv::SetJointDiscountFactors::Response::SUCCEEDED;
  } else {
    response->result_status =
        minder1_msgs::srv::SetJointDiscountFactors::Response::FAILED;
    response->result_msg = "Failed for motion generator";
  }

  if (drake_interface_) {
    std::vector<double> max_velocity_discounts;
    max_velocity_discounts.insert(max_velocity_discounts.end(),
                                  request->max_velocity_discounts.begin(),
                                  request->max_velocity_discounts.end());
    drake_interface_->setJointVelocityDiscountFactors(max_velocity_discounts);
  }
}

//////////////////////////////////////////////////////////////////////////////

JointTorquesInterface::JointTorquesInterface() {
  external_wrench_subscriber_ = this->create_subscription<WrenchStamped>(
      "~/external_wrench_commands", 10,
      [this](const WrenchStamped &msg) { externalWrenchCb(msg); });
}

void JointTorquesInterface::initializeGenerator() {
  generator_ = std::make_shared<JointTorquesControlGenerator>(
      robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_);

  RCLCPP_INFO(logger_, "⚓ Joint torques control generator initialized");
}

void JointTorquesInterface::control() {
  while (rclcpp::ok()) {
    if (!generator_->control()) {
      break;
    }
  }
}

bool JointTorquesInterface::readOnce() {
  return generator_->getCurrentState(current_state_);
}

void JointTorquesInterface::jointCommandsCb(const JointState &msg) const {}

void JointTorquesInterface::externalWrenchCb(const WrenchStamped &msg) const {
  if (!generator_) {
    return;
  }
  std::array<double, 6> external_wrench_to_simulate{};
  external_wrench_to_simulate[0] = -msg.wrench.force.x;
  external_wrench_to_simulate[1] = -msg.wrench.force.y;
  external_wrench_to_simulate[2] = -msg.wrench.force.z;
  external_wrench_to_simulate[3] = -msg.wrench.torque.x;
  external_wrench_to_simulate[4] = -msg.wrench.torque.y;
  external_wrench_to_simulate[5] = -msg.wrench.torque.z;
  generator_->setExternalWrenchToSimulate(external_wrench_to_simulate);
}

//////////////////////////////////////////////////////////////////////////////

CartesianPoseInterface::CartesianPoseInterface() {
  execute_cartesian_pose_action_server_ =
      rclcpp_action::create_server<minder1_msgs::action::ExecuteCartesianPose>(
          this, "~/execute/cartesian/pose",
          [](auto /*uuid*/, auto /*goal*/) {
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
          },
          [](const auto & /*goal_handle*/) {
            return rclcpp_action::CancelResponse::ACCEPT;
          },
          [this](const auto &goal_handle) {
            executeCartesianPoseAction(goal_handle);
          });

  RCLCPP_INFO(logger_, "Execute Cartesian pose action server started");
}

void CartesianPoseInterface::control() {
  RCLCPP_INFO_THROTTLE(logger_, *this->get_clock(), 1000, "Controlling");
}

bool CartesianPoseInterface::readOnce() { return false; }

auto CartesianPoseInterface::executeCartesianPoseAction(
    const std::shared_ptr<rclcpp_action::ServerGoalHandle<
        minder1_msgs::action::ExecuteCartesianPose>> &goal_handle) -> void {
  RCLCPP_INFO(logger_, "Got Cartesian move call");
  const auto result =
      std::make_shared<minder1_msgs::action::ExecuteCartesianPose::Result>();
  try {
    std::array<double, 16> pose_command{};
    readOnce();
    std::copy(current_state_.O_T_EE.cbegin(), current_state_.O_T_EE.cend(),
              pose_command.begin());
    for (const auto &elem : pose_command) {
      std::cout << elem << " " << std::endl;
    }
    pose_command.at(13) += 0.01;

    goal_handle->succeed(result);
    RCLCPP_INFO(logger_, "Move to Cartesian pose succeeded");
  } catch (const franka::CommandException &command_exception) {
    RCLCPP_ERROR(logger_,
                 "Command exception thrown during moving to Cartesian pose %s",
                 command_exception.what());
    goal_handle->abort(result);
  } catch (const franka::NetworkException &network_exception) {
    RCLCPP_ERROR(logger_,
                 "Network exception thrown moving to Cartesian pose %s",
                 network_exception.what());
    goal_handle->abort(result);
  }
}

void CartesianPoseInterface::relativeTransformCommandsCb(
    const TransformStamped &msg) {}

///////////////////////////////////////////////////////////////////////////////

CartesianVelocityInterface::CartesianVelocityInterface() = default;

void CartesianVelocityInterface::control() {
  RCLCPP_INFO_THROTTLE(logger_, *this->get_clock(), 1000, "Controlling");
}

bool CartesianVelocityInterface::readOnce() { return false; }

void CartesianVelocityInterface::relativeTransformCommandsCb(
    const TransformStamped &msg) {}

///////////////////////////////////////////////////////////////////////////////

CartesianPoseWithNSPTorquesInterface::CartesianPoseWithNSPTorquesInterface(): window_size_(10) {
    // External pose command subscriber
    cartesian_pose_cmd_subscriber_ = this->create_subscription<PoseStamped>(
    "~/external_pose_commands", 10,
    [this](const PoseStamped &msg) {cartesianPoseCommandsCb(msg);});
    // Desired wrench subscriber
    desired_wrench_subscriber_ = this->create_subscription<WrenchStamped>(
            "~/desired_wrench_commands", 10,
            [this](const WrenchStamped &msg) { desiredWrenchCb(msg); });
    // Sensor ee wrench subscriber
    sensor_wrench_to_world_subscriber_ = this->create_subscription<WrenchStamped>(
            "~/sensor_ee_wrench_to_link0", 10,
            [this](const WrenchStamped &msg) { externalWrenchCb(msg); });
    // Simulated external wrench
    external_simulated_wrench_subscriber_ = this->create_subscription<WrenchStamped>(
            "~/external_wrench_to_simulate", 10,
            [this](const WrenchStamped &msg) { externalSimulatedWrenchCb(msg); });
    // Reliability subscriber
    reliability_subscriber_ = this->create_subscription<Vector3>(
        "/reliability_result", 10,
        [this](const Vector3 &msg) { reliabilityCb(msg); });
    // Active Mode subscriber
    active_mode_cmd_subscriber_ = this->create_subscription<std_msgs::msg::Bool>(
            "/active_mode", 10,
            [this](const std_msgs::msg::Bool &msg) { activeModeCb(msg);});
    // Control error publisher for the cartesian controller
    control_error_publisher_ = this->create_publisher<ControlError>("~/control_error", 10);
    nsp_torque_publisher_ = this->create_publisher<JointState>("~/nsp_torque", 10);
    // Energy tank publisher for estimation of the initialized energy
    energy_estimator_publisher_ = this->create_publisher<EnergyEstimator>("~/energy_estimator", 10);

    cur_target_transform = std::make_shared<Eigen::Matrix4d>();

    last_action_timestamp_ = std::make_shared<rclcpp::Time>(0, 0, this->get_clock()->get_clock_type());

    action_intervals_ = std::make_shared<std::vector<double>>();

    avg_action_interval = std::make_shared<double>(0.0);

    this->declare_parameter("use_energy_tank", false);
    this->get_parameter("use_energy_tank", use_energy_tank_);
    if (use_energy_tank_) {
        lambda_publisher = this->create_publisher<Vector3>("~/lambda", 10);
        port_power_publisher = this->create_publisher<Vector3>("~/port_power", 10);
        coefficient_energy_level_percentage_publisher = this->create_publisher<Vector3>("~/coefficient", 10);
    }
    else {
        lambda_publisher = nullptr;
        port_power_publisher = nullptr;
        coefficient_energy_level_percentage_publisher = nullptr;
    }

}

void CartesianPoseWithNSPTorquesInterface::initializeGenerator() {
    bool use_nsp_manipulation_optimization = false;
    this->declare_parameter("use_nsp_manipulation_optimization", false);
    this->get_parameter("use_nsp_manipulation_optimization",use_nsp_manipulation_optimization);
    //---------------------------------------------------------------------------------//
    bool use_nsp_static_position_optimization = false;
    this->declare_parameter("use_nsp_static_position_optimization", false);
    this->get_parameter("use_nsp_static_position_optimization",use_nsp_static_position_optimization);
    //---------------------------------------------------------------------------------//
    bool use_mass_matrix = false;
    this->declare_parameter("use_mass_matrix", false);
    this->get_parameter("use_mass_matrix",use_mass_matrix);
    //---------------------------------------------------------------------------------//
    std::vector<double> cartesian_stiffness;
    this->declare_parameter("cartesian_stiffness", std::vector<double>{});
    this->get_parameter("cartesian_stiffness", cartesian_stiffness);
    assert(cartesian_stiffness.size() == 2 && "cartesian stiffness array must have exactly 2 elements!");
    std::array<double, 2> cartesian_stiffness_;
    std::copy(cartesian_stiffness.begin(), cartesian_stiffness.end(),cartesian_stiffness_.begin());
    //---------------------------------------------------------------------------------//
    std::string nsp_type;
    this->declare_parameter("nsp_type", "dynamically_consistent");
    this->get_parameter("nsp_type",nsp_type);
    //---------------------------------------------------------------------------------//
    std::vector<double> motion_planner_pid_vel;
    this->declare_parameter("motion_planner_pid_vel", std::vector<double>{});
    this->get_parameter("motion_planner_pid_vel", motion_planner_pid_vel);
    assert(motion_planner_pid_vel.size() == 3 && "motion_planner_pid_vel array must have exactly 3 elements!");
    std::array<double, 3> motion_planner_pid_vel_;
    std::copy(motion_planner_pid_vel.begin(), motion_planner_pid_vel.end(),motion_planner_pid_vel_.begin());
    //---------------------------------------------------------------------------------//
    std::vector<double> motion_planner_pid_acc;
    this->declare_parameter("motion_planner_pid_acc", std::vector<double>{});
    this->get_parameter("motion_planner_pid_acc", motion_planner_pid_acc);
    assert(motion_planner_pid_acc.size() == 3 && "motion_planner_pid_acc array must have exactly 3 elements!");
    std::array<double, 3> motion_planner_pid_acc_;
    std::copy(motion_planner_pid_acc.begin(), motion_planner_pid_acc.end(),motion_planner_pid_acc_.begin());
    //---------------------------------------------------------------------------------//
    bool use_admittance_controller = false;
    this->declare_parameter("use_admittance_controller", false);
    this->get_parameter("use_admittance_controller",use_admittance_controller);
    use_admittance_controller_ = use_admittance_controller;
    //---------------------------------------------------------------------------------//
    bool use_external_wrench_to_simulate = false;
    this->declare_parameter("use_external_wrench_to_simulate", false);
    this->get_parameter("use_external_wrench_to_simulate",use_external_wrench_to_simulate);
    //---------------------------------------------------------------------------------//
    bool use_ideal_action_speed = false;
    this->declare_parameter("use_ideal_action_speed", false);
    this->get_parameter("use_ideal_action_speed", use_ideal_action_speed);
    use_ideal_action_speed_ = use_ideal_action_speed;
    //---------------------------------------------------------------------------------//
    bool use_tracking_mode = false;
    this->declare_parameter("use_tracking_mode", false);
    this->get_parameter("use_tracking_mode", use_tracking_mode);
    //---------------------------------------------------------------------------------//
    std::array<double, 6> admittance_mass_;
    std::array<double, 6> admittance_damping_;
    std::array<double, 6> admittance_k_;
    if (use_admittance_controller_) {
        std::vector<double> admittance_mass;
        this->declare_parameter("admittance_mass", std::vector<double>{});
        this->get_parameter("admittance_mass", admittance_mass);
        assert(admittance_mass.size() == 6 && "admittance_mass array must have exactly 6 elements!");
        std::copy(admittance_mass.begin(), admittance_mass.end(),admittance_mass_.begin());
        //----------------------------------------------------------------------------//
        std::vector<double> admittance_damping;
        this->declare_parameter("admittance_damping", std::vector<double>{});
        this->get_parameter("admittance_damping", admittance_damping);
        assert(admittance_damping.size() == 6 && "admittance_damping array must have exactly 6 elements!");
        std::copy(admittance_damping.begin(), admittance_damping.end(),admittance_damping_.begin());
        //----------------------------------------------------------------------------//
        std::vector<double> admittance_k;
        this->declare_parameter("admittance_k", std::vector<double>{});
        this->get_parameter("admittance_k", admittance_k);
        assert(admittance_k.size() == 6 && "admittance_k array must have exactly 6 elements!");
        std::copy(admittance_k.begin(), admittance_k.end(),admittance_k_.begin());
        //--------------Initialize smart pointer for admittance controller-----------//
        std::shared_ptr<AdmittanceController> admittance_controller =
            std::make_shared<AdmittanceController>(
                admittance_mass_,
                admittance_damping_,
                admittance_k_,
                logger_);
        //------------------------------energy tank-----------------------------------//
        this->declare_parameter("estimate_energy_tank", false);
        this->get_parameter("estimate_energy_tank", estimate_energy_tank_);
        if (use_energy_tank_) {
            // std::vector<double> x_d_max;
            // this->declare_parameter("x_d_max", std::vector<double>{});
            // this->get_parameter("x_d_max", x_d_max);
            //
            // std::vector<double> x_d_dot_max;
            // this->declare_parameter("x_d_dot_max", std::vector<double>{});
            // this->get_parameter("x_d_dot_max", x_d_dot_max);
            //
            // std::vector<double> x_a_max;
            // this->declare_parameter("x_a_max", std::vector<double>{});
            // this->get_parameter("x_a_max", x_a_max);
            //
            // std::vector<double> x_a_dot_max;
            // this->declare_parameter("x_a_dot_max", std::vector<double>{});
            // this->get_parameter("x_a_dot_max", x_a_dot_max);

            double cartesian_dynamic_energy;
            this->declare_parameter("cartesian_dynamic_energy", 0.5);
            this->get_parameter("cartesian_dynamic_energy", cartesian_dynamic_energy);

            double cartesian_elastic_potential_energy;
            this->declare_parameter("cartesian_elastic_potential_energy", 0.5);
            this->get_parameter("cartesian_elastic_potential_energy", cartesian_elastic_potential_energy);

            double admittance_dynamic_energy;
            this->declare_parameter("admittance_dynamic_energy", 0.5);
            this->get_parameter("admittance_dynamic_energy", admittance_dynamic_energy);

            double admittance_elastic_potential_energy;
            this->get_parameter("admittance_elastic_potential_energy", admittance_elastic_potential_energy);
            this->declare_parameter("admittance_elastic_potential_energy", 0.5);

            double energy_lower_bound;
            this->declare_parameter("energy_lower_bound", 0.5);
            this->get_parameter("energy_lower_bound", energy_lower_bound);

            double delta_energy;
            this->declare_parameter("delta_energy", 0.1);
            this->get_parameter("delta_energy", delta_energy);

            double power_port1_max;
            this->declare_parameter("power_port1_max", 1.0);
            this->get_parameter("power_port1_max", power_port1_max);

            double power_port2_max;
            this->declare_parameter("power_port2_max", 1.0);
            this->get_parameter("power_port2_max", power_port2_max);

            double power_port3_max;
            this->declare_parameter("power_port3_max", 1.0);
            this->get_parameter("power_port3_max", power_port3_max);

            double k_for_eta;
            this->declare_parameter("k_for_eta", 10.0);
            this->get_parameter("k_for_eta", k_for_eta);

            // Eigen::Matrix<double, 6, 6> k_x;
            // k_x.setZero();
            // k_x.topLeftCorner(3,3) = cartesian_stiffness[0] * Eigen::MatrixXd::Identity(3,3);
            // k_x.bottomRightCorner(3,3) << cartesian_stiffness[1] * Eigen::MatrixXd::Identity(3,3);
            //
            // //TODO: the initialization of mc for energy tank
            //
            // Eigen::Matrix<double, 6, 6> k_a;
            // Eigen::Matrix<double, 6, 1> k_a_vector;
            // for (size_t i = 0; i < admittance_k.size(); ++i) {
            //     k_a_vector(i, 0) = admittance_k[i];
            // }
            // k_a = k_a_vector.asDiagonal();
            //
            // Eigen::Matrix<double, 6, 6> m_a;
            // Eigen::Matrix<double, 6, 1> m_a_vector;
            // for (size_t i = 0; i < admittance_mass.size(); ++i) {
            //     m_a_vector(i, 0) = admittance_mass[i];
            // }
            // m_a = m_a_vector.asDiagonal();
            // initialize the energy tank

            energy_tank_ptr = std::make_shared<EnergyTank>(
                cartesian_dynamic_energy,
                cartesian_elastic_potential_energy,
                admittance_dynamic_energy,
                admittance_elastic_potential_energy,
                energy_lower_bound,
                delta_energy,
                power_port1_max,
                power_port2_max,
                power_port3_max,
                k_for_eta);

            generator_ = std::make_shared<CartesianImpedanceNSPControlGenerator>(
                robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_,
                use_mass_matrix, use_nsp_manipulation_optimization, use_nsp_static_position_optimization,
                cartesian_stiffness_, nsp_type, motion_planner_pid_vel_, motion_planner_pid_acc_,
                admittance_controller, use_external_wrench_to_simulate, use_tracking_mode,
                energy_tank_ptr, estimate_energy_tank_);
        }
        else {
            //---------------------------------------------------------------------------//
            generator_ = std::make_shared<CartesianImpedanceNSPControlGenerator>(
            robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_,
            use_mass_matrix, use_nsp_manipulation_optimization, use_nsp_static_position_optimization, cartesian_stiffness_,
            nsp_type,
            motion_planner_pid_vel_,
            motion_planner_pid_acc_,
            admittance_controller,
            use_external_wrench_to_simulate,
            use_tracking_mode,
            estimate_energy_tank_);
            energy_tank_ptr = nullptr;
            RCLCPP_INFO(logger_, "⚓ Customized cartesian impedance control generator "
                                 "with admittance controller initialized");
        }
    }
    else {
        generator_ = std::make_shared<CartesianImpedanceNSPControlGenerator>(
        robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_,
        use_mass_matrix, use_nsp_manipulation_optimization, use_nsp_static_position_optimization,cartesian_stiffness_,
        nsp_type,
        motion_planner_pid_vel_,
        motion_planner_pid_acc_,
        use_external_wrench_to_simulate,
        use_tracking_mode);
        energy_tank_ptr = nullptr;
    }
    //-----------------------------------DEBUG--------------------------------------//
    if(use_mass_matrix){
      RCLCPP_INFO_STREAM(logger_, "⚓ Mass matrix is used for cartesian impedance control.");
    }
    else{
      RCLCPP_INFO_STREAM(logger_, "⚓ Mass matrix is not used for cartesian impedance control.");
    }
    if(use_tracking_mode){
        RCLCPP_INFO_STREAM(logger_, "⚓ Tracking mode is used for cartesian impedance control.");
    }
    else{
        RCLCPP_INFO_STREAM(logger_, "⚓ Tracking mode is not used for cartesian impedance control.");
    }
    RCLCPP_INFO_STREAM(logger_, "🎲 Cartesian stiffness is set as:");
    logArrayLike(logger_, cartesian_stiffness_);
    RCLCPP_INFO_STREAM(logger_, "⚓Null space matrix is set as " << nsp_type);
    RCLCPP_INFO_STREAM(logger_, "🎲 Motion_planner_pid_vel set as:");
    logArrayLike(logger_, motion_planner_pid_vel_);
    RCLCPP_INFO_STREAM(logger_, "🎲 Motion_planner_pid_acc is set as:");
    logArrayLike(logger_, motion_planner_pid_acc_);
    if (use_admittance_controller) {
        RCLCPP_INFO_STREAM(logger_, "⚓ Admittance controller is used.");
        RCLCPP_INFO_STREAM(logger_, "🎲 Admittance mass is set as:");
        logArrayLike(logger_, admittance_mass_);
        RCLCPP_INFO_STREAM(logger_, "🎲 Admittance damping is set as:");
        logArrayLike(logger_, admittance_damping_);
        RCLCPP_INFO_STREAM(logger_, "🎲 Admittance k is set as:");
        logArrayLike(logger_, admittance_k_);
    }
    if (generator_) {
        RCLCPP_INFO(logger_, "⚓ Customized cartesian impedance control generator initialized");
    }
    else RCLCPP_ERROR(logger_, "motion generator initilization failed.");
}

void CartesianPoseWithNSPTorquesInterface::control() {
    while (rclcpp::ok()) {
        if (!generator_->control()) {
            break;
        }
    }
}

bool CartesianPoseWithNSPTorquesInterface::readOnce() {
    ControlError control_error_msg;
    control_error_msg.header.frame_id = arm_id_ + "link0";
    control_error_msg.header.stamp = this->get_clock()->now();
    generator_->getControlError(control_error_msg);
    control_error_publisher_->publish(control_error_msg);

    JointState nsp_wrench_msg;
    nsp_wrench_msg.header.stamp = this->get_clock()->now();
    nsp_wrench_msg.name.insert(nsp_wrench_msg.name.end(), joint_names_->begin(),
                       joint_names_->end());
    generator_->getNspTorque(nsp_wrench_msg);
    nsp_torque_publisher_->publish(nsp_wrench_msg);

    if (use_admittance_controller_ && estimate_energy_tank_) {
        EnergyEstimator energy_estimator_msg;
        energy_estimator_msg.header.stamp = this->get_clock()->now();
        generator_->getEnergyEstimator(energy_estimator_msg);
        energy_estimator_publisher_->publish(energy_estimator_msg);
    }

    if (use_energy_tank_) {
        Vector3 lambda_msg, coefficient_energy_level_percentage_msg, port_power_msg;
        energy_tank_ptr->get_port_power_msg(port_power_msg);
        energy_tank_ptr->get_lambda_msg(lambda_msg);
        energy_tank_ptr->get_coefficient_msg(coefficient_energy_level_percentage_msg);

        port_power_publisher->publish(port_power_msg);
        lambda_publisher->publish(lambda_msg);
        coefficient_energy_level_percentage_publisher->publish(coefficient_energy_level_percentage_msg);
    }

    return generator_->getCurrentState(current_state_);
}

void CartesianPoseWithNSPTorquesInterface::jointCommandsCb(const JointState &msg) const {}

void CartesianPoseWithNSPTorquesInterface::cartesianPoseCommandsCb(const PoseStamped &msg) const {
    if (!generator_) {
        return;
    }
    // calculate the average action topic interval
    auto current_timestamp = rclcpp::Time(msg.header.stamp, this->get_clock()->get_clock_type());
    if(*last_action_timestamp_ != rclcpp::Time(0, 0, this->get_clock()->get_clock_type())){
        double interval = (current_timestamp.seconds() - last_action_timestamp_->seconds());
        action_intervals_->push_back(interval);

        if (action_intervals_->size() > window_size_){
            action_intervals_->erase(action_intervals_->begin());
        }

        *avg_action_interval = std::accumulate(
                action_intervals_->begin(), action_intervals_->end(), 0.0) / action_intervals_->size();
        RCLCPP_INFO(this->get_logger(), "Average interval: %.6f seconds", *avg_action_interval);
    }
    *last_action_timestamp_ = current_timestamp;

    Eigen::Matrix4d target_transform;
    geometryPoseToEigenMatrix(msg.pose, target_transform);

    if (pose_frame_id_ == "kFlange") {
        Eigen::Matrix4d F_T_EE;
        frankaPoseArrayToEigenMatrix(current_state_.F_T_EE, F_T_EE);
        target_transform = target_transform * F_T_EE;
    }
    else if (pose_frame_id_ == "kEndEffector") {}
    else {
        RCLCPP_ERROR(logger_, "Unknown pose frame id");
    }

    if (msg.header.frame_id == "base_link") {
        Eigen::Matrix4d m_base_to_o;
        getSE3Inverse(m_o_to_base, m_base_to_o);
        target_transform = m_base_to_o * target_transform;
    }
    *cur_target_transform = target_transform;
    if (use_ideal_action_speed_ && *avg_action_interval != 0.0){
        generator_->setTargetTransformationMatrix(target_transform, *avg_action_interval);
        RCLCPP_INFO(logger_, "The target pose has been set. avg_time is %.6f", *avg_action_interval);
    }
    else generator_->setTargetTransformationMatrix(target_transform);
}

// The desired wrench should be transformed into world frame by default
void CartesianPoseWithNSPTorquesInterface::desiredWrenchCb(const WrenchStamped &msg) const{
    if (!generator_) {
        return;
    }
    Eigen::Vector3d desired_force;
    Eigen::Vector3d desired_torque;
    desired_force[0] = msg.wrench.force.x;
    desired_force[1] = msg.wrench.force.y;
    desired_force[2] = msg.wrench.force.z;
    desired_torque[0] = msg.wrench.torque.x;
    desired_torque[1] = msg.wrench.torque.y;
    desired_torque[2] = msg.wrench.torque.z;
    generator_->setDesiredWrench(desired_force, desired_torque);
}
// The desired wrench should be transformed into world frame by default
void CartesianPoseWithNSPTorquesInterface::externalWrenchCb(const WrenchStamped &msg) const{
    if (!generator_) {
        return;
    }
    Eigen::Vector3d external_force;
    Eigen::Vector3d external_torque;
    external_force[0] = msg.wrench.force.x;
    external_force[1] = msg.wrench.force.y;
    external_force[2] = msg.wrench.force.z;
    external_torque[0] = msg.wrench.torque.x;
    external_torque[1] = msg.wrench.torque.y;
    external_torque[2] = msg.wrench.torque.z;
    generator_->setExternalWrench(external_force, external_torque);
}

// For setting the simulated external wrench from the follower arm
void CartesianPoseWithNSPTorquesInterface::externalSimulatedWrenchCb(const WrenchStamped &msg) const{
    if (!generator_) {
        return;
    }
    std::array<double, 6> external_wrench_to_simulate{};
    external_wrench_to_simulate[0] = static_cast<double>(msg.wrench.force.x);
    external_wrench_to_simulate[1] = static_cast<double>(msg.wrench.force.y);
    external_wrench_to_simulate[2] = static_cast<double>(msg.wrench.force.z);
    external_wrench_to_simulate[3] = static_cast<double>(msg.wrench.torque.x);
    external_wrench_to_simulate[4] = static_cast<double>(msg.wrench.torque.y);
    external_wrench_to_simulate[5] = static_cast<double>(msg.wrench.torque.z);
    // The input of the "generator_->setExternalWrenchToSimulate" should be the expected perceived wrench
    // at ee relative to link0
    generator_->setExternalWrenchToSimulate(external_wrench_to_simulate);
}

// For altering between the active control mode or back to home position mode
void CartesianPoseWithNSPTorquesInterface::activeModeCb(const std_msgs::msg::Bool &msg) const {
    if (!generator_) {
        return;
    }
    bool is_in_active_mode = msg.data;
    *last_action_timestamp_ = rclcpp::Time(0, 0, this->get_clock()->get_clock_type());
    this->generator_->set_active_mode_status(is_in_active_mode);
    if(is_in_active_mode){
        RCLCPP_INFO(logger_, "Active control mode is activated.");
    }else{
        RCLCPP_INFO(logger_, "Active control mode is deactivated. The arm is slowly returned back to home pose.");
    }
}

void CartesianPoseWithNSPTorquesInterface::reliabilityCb(const Vector3 &msg) const {
    if (!generator_) {
        return;
    }
    double const reliability = msg.x;
    generator_->setReliability(reliability);
}

//////////////////////////////////////////////////////////////////////////////

LeaderArmControlInterface::LeaderArmControlInterface() {
    external_wrench_subscriber_ = this->create_subscription<WrenchStamped>(
        "~/external_wrench_commands", 10,
        [this](const WrenchStamped &msg) { externalWrenchCb(msg); });
}

void LeaderArmControlInterface::initializeGenerator() {
    generator_ = std::make_shared<LeaderArmControlGenerator>(
        robot_, model_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_);

    RCLCPP_INFO(logger_, "⚓ Joint torques control generator initialized");
}

void LeaderArmControlInterface::control() {
    while (rclcpp::ok()) {
        if (!generator_->control()) {
            break;
        }
    }
}

bool LeaderArmControlInterface::readOnce() {
    return generator_->getCurrentState(current_state_);
}

void LeaderArmControlInterface::jointCommandsCb(const JointState &msg) const {}

void LeaderArmControlInterface::externalWrenchCb(const WrenchStamped &msg) const {
    if (!generator_) {
        return;
    }
    std::array<double, 6> external_wrench_to_simulate{};
    external_wrench_to_simulate[0] = -msg.wrench.force.x;
    external_wrench_to_simulate[1] = -msg.wrench.force.y;
    external_wrench_to_simulate[2] = -msg.wrench.force.z;
    external_wrench_to_simulate[3] = -msg.wrench.torque.x;
    external_wrench_to_simulate[4] = -msg.wrench.torque.y;
    external_wrench_to_simulate[5] = -msg.wrench.torque.z;
    generator_->setExternalWrenchToSimulate(external_wrench_to_simulate);
}



//////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////

ImpedanceInterface::ImpedanceInterface() {

  varibale_impedance_active_ = false;

  external_wrench_subscriber_ = this->create_subscription<WrenchStamped>(
      "~/external_wrench_commands", 10,
      [this](const WrenchStamped &msg) { externalWrenchCb(msg); });

  // External pose command subscriber
  tcp_pose_cmd_subscriber_ = this->create_subscription<PoseStamped>(
  "~/external_pose_commands", 1,
  [this](const PoseStamped &msg) {cartesianPoseCommandsCb(msg);});

  // 在构造函数或初始化函数中创建
  tcp_cmd_wrench_subscriber_ = this->create_subscription<geometry_msgs::msg::WrenchStamped>(
      "~/tcp_cmd_wrench", 1,
      [this](const geometry_msgs::msg::WrenchStamped &msg) { wrenchCommandsCb(msg); });

  tcp_cmd_velocity_subscriber_ = this->create_subscription<WrenchStamped>(
    "~/tcp_cmd_velocity", 10,
    [this](const WrenchStamped &msg) { velocityCommandsCb(msg); });

  tcp_pose_publisher_ = this->create_publisher<PoseStamped>("~/tcp_pose", 10);
  tcp_velocity_publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("~/tcp_velocity", 10);
  tcp_external_wrench_publisher_ = this->create_publisher<geometry_msgs::msg::WrenchStamped>("~/tcp_wrench", 10);

  avg_action_interval = std::make_shared<double>(0.0);
  action_intervals_ = std::make_shared<std::vector<double>>();
  last_action_timestamp_ = std::make_shared<rclcpp::Time>(0, 0, this->get_clock()->get_clock_type());

}

void ImpedanceInterface::initializeGenerator() {

  std::string robot_name;
  this->declare_parameter("robot_name", "franka");
  this->get_parameter("robot_name",robot_name);
  //---------------------------------------------------------------------------------//

  this->set_parameter(rclcpp::Parameter("ros2_loop_rate", 1000));
  this->get_parameter("ros2_loop_rate", ros_rate_);
  rate_ = std::make_shared<rclcpp::Rate>(ros_rate_);

  this->declare_parameter("robot_description_urdf", "");
  std::string robot_description_urdf;
  this->get_parameter("robot_description_urdf", robot_description_urdf);

  generator_ = std::make_shared<ImpedanceControlGenerator>(
    robot_, model_, arm_, logger_, discount_factors_, homeJointArray_, homeTransformMatrix_);

  while (rclcpp::ok() && ! readOnce()) {
    RCLCPP_INFO(logger_, "ImpedanceInterface::initializeGenerator readOnce Failed");
    usleep(100000);
  }

  arm_ = std::make_shared<Franka>(*this, arm_id_, robot_description_urdf, robot_ip_, ros_rate_, current_state_);
  generator_->arm_ = arm_;

  RCLCPP_INFO(logger_, "⚓ Joint torques control generator initialized");

  external_target_wrench_.setZero();
  external_target_velocity_.setZero();
}

void ImpedanceInterface::control() {
    // ========== 创建实验控制器 ==========
    std::string experiment_type = "biceps_curl";
    this->declare_parameter("experiment_type", experiment_type);
    this->get_parameter("experiment_type", experiment_type);

    auto base_experiment = ExperimentFactory::instance().create(experiment_type);
    if (!base_experiment) {
      RCLCPP_ERROR(this->get_logger(), "Unknown experiment type: %s", experiment_type.c_str());
      return;
    }
    experiment_ = std::dynamic_pointer_cast<ImpedanceExperimentBase>(base_experiment);
    if (!experiment_) {
      RCLCPP_ERROR(this->get_logger(), "Experiment is not ImpedanceExperimentBase");
      return;
    }

    // ========== 初始化机械臂状态 ==========
    arm_->updateState(current_state_);

    // ========== 初始化实验 ==========
    if (!experiment_->initialize(this, arm_.get(), arm_id_, ros_rate_)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize experiment");
        return;
    }

    // ========== 注入外部组件 ==========
    experiment_->setGenerator(generator_.get());
    experiment_->setPublishers(tcp_pose_publisher_, tcp_velocity_publisher_, tcp_external_wrench_publisher_);

    RCLCPP_INFO(this->get_logger(), "keyManager_ pointer: %p", static_cast<void*>(experiment_->keyManager_.get()));


    // 获取 namespace，去掉开头的 '/'
    std::string ns = this->get_namespace();
    if (!ns.empty() && ns[0] == '/') {
      ns = ns.substr(1);
    }

    // 替换 '/' 为 '_'（如果有多级 namespace）
    std::replace(ns.begin(), ns.end(), '/', '_');

    std::string grasp_action = "/" + ns + "/franka_gripper_interface/grasp";
    // 创建 GripperController
    std::unique_ptr<GripperController> gripper_ = std::make_unique<GripperController>(
      this,
      experiment_->keyManager_.get(),
      ns,
      grasp_action
  );


    // 获取 end_effector_type 参数
    std::string ee_type = this->declare_parameter("end_effector_type", "none");
    RCLCPP_INFO(this->get_logger(), "end_effector_type set as: %s", ee_type.c_str());
    gripper_->initFromParam(ee_type);

    // ========== 控制循环 ==========
    std::chrono::microseconds target_interval(1000000 / static_cast<int>(ros_rate_));
    auto next_time_point = std::chrono::high_resolution_clock::now() + target_interval;

    while (experiment_->shouldContinue()) {
        // 更新机械臂状态
        arm_->updateState(current_state_);

        // 检查紧急停止
        if (experiment_->hasEmergencyStop()) {
            RCLCPP_ERROR(this->get_logger(), "EMERGENCY STOP!");
            arm_->stop();
            break;
        }

        // 运行实验更新（包含所有逻辑）
        experiment_->update();

        // 速率限制
        auto now = std::chrono::high_resolution_clock::now();
        if (now < next_time_point) {
            std::this_thread::sleep_until(next_time_point);
            next_time_point += target_interval;
        } else {
            next_time_point = now + target_interval;
        }
    }

    // ========== 关闭 ==========
    RCLCPP_WARN(this->get_logger(), "Main shutdown.");
    experiment_->shutdown();

    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    rclcpp::shutdown();
    usleep(100000);
}

void ImpedanceInterface::handleControlStartup(ExperimentControllerBase* experiment) {
    // 如果需要保留原来的控制启动逻辑，可以放在这里
    // 或者也可以移到实验类中
}

// void ImpedanceInterface::control() {
//   // while (rclcpp::ok()) {
//   //   if (!generator_->control()) {
//   //     break;
//   //   }
//   // }
//   std::chrono::microseconds target_interval(1000000 / static_cast<int>(ros_rate_));
//   auto next_time_point = std::chrono::high_resolution_clock::now() + target_interval;
//   int loop_counter = 0;
//
//   std::unique_ptr<ControlNode> control_start_Listener;
//
//   control_start_Listener = std::make_unique<ControlNode>(
//     this->shared_from_this(),  // 如果类继承了 enable_shared_from_this
//     arm_id_,
//     &(arm_->joint->commond->force),
//     3);
//   control_start_Listener->startPublishing();
//
//   // // 调试：打印所有参数
//   // auto params = this->list_parameters({}, 10);
//   // RCLCPP_INFO(this->get_logger(), "All parameters:");
//   // for (const auto& name : params.names) {
//   //   RCLCPP_INFO(this->get_logger(), "  %s", name.c_str());
//   // }
//
//   std::shared_ptr<VariableImpedance<6>> adpt_imp_;
//   adpt_imp_ = std::make_shared<VariableImpedance<6>>();
//   adpt_imp_->loadParameters(this, "variable_impedance");
//   adpt_imp_->setControlPeriod(1.0/ros_rate_);
//   adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
//
//   // adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
//
//   // 声明并获取参数
//   std::vector<double> stiffness_tcp, damping_tcp, inertia_tcp;
//   this->declare_parameter("stiffness_tcp", std::vector<double>{300.0, 300.0, 300.0, 20.0, 20.0, 20.0});
//   this->declare_parameter("damping_tcp", std::vector<double>{20.0, 20.0, 20.0, 3.0, 3.0, 3.0});
//   this->declare_parameter("inertia_tcp", std::vector<double>{1.0, 1.0, 1.0, 0.1, 0.1, 0.1});
//
//   this->get_parameter("stiffness_tcp", stiffness_tcp);
//   this->get_parameter("damping_tcp", damping_tcp);
//   this->get_parameter("inertia_tcp", inertia_tcp);
//
//   // 声明并获取参数
//   std::vector<double> start_tcp_position, end_tcp_position;
//
//   this->declare_parameter("start_tcp_position", std::vector<double>(16, 0.0));
//   this->declare_parameter("end_tcp_position", std::vector<double>(16, 0.0));
//
//   this->get_parameter("start_tcp_position", start_tcp_position);
//   this->get_parameter("end_tcp_position", end_tcp_position);
//
//   std::string VIC_algo_name = "constant";  // 默认值
//   this->declare_parameter("variable_impedance_type", VIC_algo_name);
//   this->get_parameter("variable_impedance_type", VIC_algo_name);
//
//   Eigen::Matrix4d start_tcp;
//   Eigen::Matrix4d end_tcp;
//   // 填充矩阵
//   for (int j = 0; j < 4; ++j) {
//     for (int k = 0; k < 4; ++k) {
//       start_tcp(j, k) = start_tcp_position[k * 4 + j];
//       end_tcp(j, k) = end_tcp_position[k * 4 + j];
//     }
//   }
//
//   arm_->updateState(current_state_);
//
//   arm_->tcp->desired->position = arm_->tcp->actual->position;
//   external_target_pose_ = arm_->tcp->actual->position;
//   arm_->tcp->desired->vel.setZero();
//   arm_->tcp->desired->force.setZero();
//   arm_->tcp->desired->acc.setZero();
//
//   KeyManager keyManager;
//   Eigen::Matrix<double, 6, 1> Fr = Eigen::Matrix<double, 6, 1>::Zero();
//   std::unique_ptr<Cartesian_Trajectory> CT;
//   CT = std::make_unique<Cartesian_Trajectory>(1.0 / ros_rate_, 1);
//   keyManager.addListener(CT.get());
//   // CT->addTrajectory(::Pose(start_tcp), 0.05, 1, 10, 0.5, 5, 50, Fr);
//   // CT->addTrajectory(::Pose(end_tcp), 0.05, 1, 10, 0.5, 5, 50, Fr);
//   CT->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
//
//   // ========== Create experiment controller ==========
//   auto experimentController = std::make_shared<BicepsCurlExperimentController>(adpt_imp_, ros_rate_);
//   experimentController->setInitialPose(start_tcp);
//   experimentController->setTrajectoryGenerator(CT.get());
//   experimentController->setVariableMode(VIC_algo_name);
//   keyManager.addListener(experimentController.get());
//
//   // 从ROS2参数加载配置
//   if (!experimentController->loadConfigFromNode(this)) {
//     RCLCPP_WARN(this->get_logger(), "Failed to load config from parameters, using defaults");
//   }
//
//   // 注册实验控制器到 ControlNode
//   control_start_Listener->registerBicepsCurlExperiment(experimentController);
//
//   // Track trajectory completion status
//   bool trajectoryCompleted = false;
//
//   // init record
//   std::cout << "****** Init record module ******" << std::endl;
//
//   auto start = std::chrono::high_resolution_clock::now();
//
//   Record::Time_Stamp timeStamp = Record::Time_Stamp(Record::Time_Type::now());
//   std::string record_folder = this->declare_parameter<std::string>("record_folder", "");
//   Record record(record_folder, false);
//
//   // 获取 namespace，去掉开头的 '/'
//   std::string ns = this->get_namespace();
//   if (!ns.empty() && ns[0] == '/') {
//     ns = ns.substr(1);
//   }
//
//   // 替换 '/' 为 '_'（如果有多级 namespace）
//   std::replace(ns.begin(), ns.end(), '/', '_');
//
//   // 使用时拼接
//   Record::File_Handle record_tcp_actual_pose = record.addDataFile(ns + "_tcp_actual_pose");
//   Record::File_Handle record_tcp_actual_vel = record.addDataFile(ns + "_tcp_actual_vel");
//   Record::File_Handle record_tcp_actual_force = record.addDataFile(ns + "_tcp_actual_force");
//
//   Record::File_Handle record_tcp_desired_pose = record.addDataFile(ns + "_tcp_desired_pose");
//   Record::File_Handle record_tcp_desired_vel = record.addDataFile(ns + "_tcp_desired_vel");
//   Record::File_Handle record_tcp_desired_force = record.addDataFile(ns + "_tcp_desired_force");
//
//   Record::File_Handle record_stiffness = record.addDataFile(ns + "_stiffness");
//   Record::File_Handle record_damping = record.addDataFile(ns + "_damping");
//   Record::File_Handle record_Kv = record.addDataFile(ns + "_Kv");
//   Record::File_Handle record_imp_inertia = record.addDataFile(ns + "_imp_inertia");
//   Record::File_Handle record_imp_inertia_66 = record.addDataFile(ns + "_imp_inertia_66");
//   Record::File_Handle record_actual_inertia_66 = record.addDataFile(ns + "_actual_inertia_66");
//
//   Record::File_Handle record_tcp_command_torque = record.addDataFile(ns + "_tcp_command_torque");
//
//   Record::File_Handle record_exp_state = record.addDataFile(ns + "_exp_state");
//   Record::File_Handle record_exp_data = record.addDataFile(ns + "_exp_data");
//
//   Eigen::Matrix<double, 7, 1> command_torque;
//
//   bool is_left = (arm_id_.find("left") != std::string::npos);
//   std::string self_name  = is_left ? "left_leader_arm" : "right_leader_arm";
//   std::string other_name = is_left ? "right_leader_arm" : "left_leader_arm";
//
//   auto sync_ = std::make_unique<ArmSync>(this, self_name, other_name);
//
//   bool sync_started_ = false;
//
//   // control loop
//   while (rclcpp::ok() && !arm_->stopFlag) {
//
//     arm_->updateState(current_state_);
//     Eigen::Vector3d position_error;
//     position_error = arm_->tcp->actual->position.trans() - arm_->tcp->desired->position.trans();
//     control_start_Listener->setPositionError(position_error);
//     timeStamp = Record::Time_Stamp(Record::Time_Type::now());
//
//     // ========== 新增：紧急停止检查 ==========
//     if (control_start_Listener->hasEmergencyStopRequest()) {
//       RCLCPP_ERROR(this->get_logger(), "EMERGENCY STOP ACTIVATED!");
//       arm_->stop();
//       break;
//     }
//
//     // // ========== not need ==========
//     // CT->updateMPCTrajectory();
//     //
//     // if (arm_->mode == 1) {
//     //   arm_->tcp->desired->position = CT->MPC_trajectory[0].pose;
//     // }
//     // else if (arm_->mode == 2) {
//     //   arm_->tcp->desired->position = external_target_pose_;
//     // }
//     // // ========== not need ==========
//
//
//     // ========== Check trajectory setup flags ==========
//     if (experimentController->shouldSetupInitTrajectory()) {
//         // Setup trajectory to initial position
//         CT->addTrajectory(::Pose(start_tcp), 0.05, 1, 10, 0.5, 5, 50, Fr);
//         CT->simEnterKeyPress();
//         CT->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
//         experimentController->clearSetupInitTrajectoryFlag();
//         trajectoryCompleted = false;
//     }
//
//     if (experimentController->shouldTrajectoryRecorded()) {
//       // Setup trajectory to fitted start position
//       auto temp_pose = arm_->tcp->actual->position;
//       temp_pose.trans()[0] = temp_pose.trans()[0] + 0.001;
//       temp_pose.rot() = ::Pose(start_tcp).rot();
//       CT->addTrajectory(::Pose(arm_->tcp->actual->position), 0.05, 1, 10, 0.5, 5, 50, Fr);
//       CT->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
//       CT->simEnterKeyPress();
//       CT->updateMPCTrajectory();
//       experimentController->clearSetupTrajectoryRecorded();
//       trajectoryCompleted = false;
//     }
//
//     if (experimentController->shouldSetupFittedStartTrajectory()) {
//         // Setup trajectory to fitted start position
//         Eigen::Matrix4d fittedStart = experimentController->getFittedStartPose();
//         fittedStart.block<3,3>(0, 0) = ::Pose(start_tcp).rot();
//         CT->addTrajectory(::Pose(fittedStart), 0.05, 1, 10, 0.5, 5, 50, Fr);
//         CT->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
//         CT->simEnterKeyPress();
//         experimentController->clearSetupFittedStartTrajectoryFlag();
//         trajectoryCompleted = false;
//     }
//
//     // ========== Update trajectory and check completion ==========
//     if (experimentController->needsTrajectoryTracking()) {
//         CT->updateMPCTrajectory();
//
//         // Check if trajectory is completed (you may need to implement this check)
//         // This is a simplified check based on position error
//         // Eigen::Vector3d posError = CT->MPC_trajectory[0].pose.T().block<3,1>(0,3) -
//         //                            arm_->tcp->actual->position.T().block<3,1>(0,3);
//         if (CT->isFinished()) {
//             trajectoryCompleted = true;
//         }
//     }
//     // ========== Update trajectory and check completion ==========
//
//     // ============= Update Syn Fitted Dat  =============
//     if (experimentController->shouldSetupSynFittedData()) {
//       if (!sync_started_) {
//         sync_->startSync(experimentController->getthieFitDate());
//         sync_started_ = true;
//         RCLCPP_INFO(this->get_logger(), "Start Sync fitted data...");
//       }
//
//       if (sync_->update()) {
//         auto other_param = sync_->getOtherParam();
//         RCLCPP_INFO(this->get_logger(),
//             "Sync fitted data finished: [%.2f, %.2f, %.2f, %.2f]",
//             other_param[0], other_param[1], other_param[2],other_param[3]);
//         experimentController->synFitDate(other_param);
//         experimentController->clearSetupSynFittedData();
//         // sync_started_ 保持 true 或重置都行，看你下次还需不需要同步
//       }
//     }
//     // ============= Update Syn Fitted Dat  =============
//
//     // ========== Update experiment controller ==========
//     Eigen::Matrix4d currentPose = arm_->tcp->actual->position.T();
//     Eigen::Matrix<double, 6, 1> currentVel = arm_->tcp->actual->vel;
//     experimentController->update(currentPose, currentVel, trajectoryCompleted);
//
//     // Reset trajectory completed flag after handling
//     if (trajectoryCompleted) {
//         trajectoryCompleted = false;
//     }
//
//     // ========== Set desired position based on experiment state ==========
//     ExperimentState expState = experimentController->getCurrentState();
//
//     switch (expState) {
//         case ExperimentState::MOVING_TO_INIT:
//         case ExperimentState::MOVING_TO_FITTED_START:
//         case ExperimentState::TRAJECTORY_RECORDED:
//             // Use trajectory tracking
//             arm_->tcp->desired->position = CT->MPC_trajectory[0].pose;
//             // arm_->tcp->desired->vel = CT->MPC_trajectory[0].velocity;
//             arm_->tcp->desired->vel.setZero();
//             break;
//         case ExperimentState::FREE_DRAG_MODE:
//         case ExperimentState::TRAJECTORY_RECORDING:
//             // Free drag mode: desired position follows actual position
//             arm_->tcp->desired->position = arm_->tcp->actual->position;
//             arm_->tcp->desired->position.rot() = ::Pose(start_tcp).rot();
//             arm_->tcp->desired->vel.setZero();
//             break;
//
//         case ExperimentState::EXPERIMENT_RUNNING:
//             // Use circular trajectory target
//             arm_->tcp->desired->position = ::Pose(experimentController->getCurrentTargetPose());
//             arm_->tcp->desired->vel = experimentController->getTargetVelocity();
//             break;
//
//         case ExperimentState::EXPERIMENT_PAUSED:
//         case ExperimentState::WAIT_FOR_FREE_DRAG:
//         case ExperimentState::WAIT_FOR_EXPERIMENT:
//             // Hold current position
//             // desired position remains unchanged
//             break;
//
//         case ExperimentState::IDLE:
//         case ExperimentState::EXPERIMENT_COMPLETED:
//         case ExperimentState::ERROR_STATE:
//         default:
//             // Maintain current desired position
//             break;
//     }
//
//     // ========== ROS topic publishing ==========
//     auto pose_msg = PoseStamped();
//     pose_msg.header.stamp = this->get_clock()->now();
//     pose_msg.header.frame_id = "tcp";
//     eigenMatrixToGeometryPose(arm_->tcp->actual->position.T(), pose_msg.pose);
//     tcp_pose_publisher_->publish(pose_msg);
//
//     geometry_msgs::msg::WrenchStamped wrench_msg;
//     wrench_msg.header.stamp = this->now();
//     wrench_msg.header.frame_id = "tcp";
//     wrench_msg.wrench.force.x = arm_->tcp->actual->force[0];
//     wrench_msg.wrench.force.y = arm_->tcp->actual->force[1];
//     wrench_msg.wrench.force.z = arm_->tcp->actual->force[2];
//     wrench_msg.wrench.torque.x = arm_->tcp->actual->force[3];
//     wrench_msg.wrench.torque.y = arm_->tcp->actual->force[4];
//     wrench_msg.wrench.torque.z = arm_->tcp->actual->force[5];
//     tcp_external_wrench_publisher_->publish(wrench_msg);
//     // ========== ROS topic publishing ==========
//
//     // ========== Impedance control computation ==========
//     Eigen::Matrix<double, 6, 1> IMP_command_force_;
//     Eigen::Matrix<double, 6, 1> F_com;
//     F_com.setZero();
//     F_com.head(3) = adpt_imp_->ap_.e.trans * adpt_imp_->ap_.F_com.trans / adpt_imp_->ap_.e_norm.trans;
//     F_com.tail(3) = adpt_imp_->ap_.e.rot * adpt_imp_->ap_.F_com.rot / adpt_imp_->ap_.e_norm.rot;
//
//     // IMP_command_force_ = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get()) - F_com;
//
//     // IMP_command_force_ = arm_->CD.lambda * adpt_imp_->ap_.H.inverse() * ( adpt_imp_->KDForce(arm_->tcp->desired.get(),
//     //   arm_->tcp->actual.get()) + arm_->tcp->actual->force ) - F_com - arm_->tcp->actual->force;
//
//     Eigen::Matrix<double,6,1> circle_forcce;
//     circle_forcce.setZero();
//     double circle_vel_desired = std::sqrt(std::pow(arm_->tcp->desired->vel[0],2) + std::pow(arm_->tcp->desired->vel[2],2));
//     circle_forcce.head(3) = experimentController->getCircelVector() * circle_vel_desired * circle_vel_desired / experimentController->getCircelRedais();
//
//     if (adpt_imp_->getCurrentAlgorithm() == ImpedanceAlgorithm::ADAPTIVE) {
//       arm_->tcp->desired->force[2] = -experimentController->bais_force;
//       IMP_command_force_ = arm_->CD.lambda * adpt_imp_->ap_.H.inverse() * (
//             (-(arm_->tcp->actual->position - arm_->tcp->desired->position).array() * adpt_imp_->target_K_.array()).matrix()
//             + ( -(arm_->tcp->actual->vel - arm_->tcp->desired->vel).array() * adpt_imp_->target_Kv_.array()).matrix()
//             + ( - arm_->tcp->actual->vel.array() * adpt_imp_->target_D_.array()).matrix() + (arm_->tcp->actual->force - arm_->tcp->desired->force))
//             - F_com - (arm_->tcp->actual->force - arm_->tcp->desired->force) + circle_forcce;
//     } else if (adpt_imp_->getCurrentAlgorithm() == ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT) {
//       IMP_command_force_ = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get()) - arm_->tcp->actual->force * 0.6;
//     } else if (adpt_imp_->getCurrentAlgorithm() == ImpedanceAlgorithm::FREE_DRAG || adpt_imp_->getCurrentAlgorithm() == ImpedanceAlgorithm::TELE_LEADER_CONSTANT) {
//       arm_->tcp->desired->force[2] = -experimentController->bais_force;
//
//       IMP_command_force_ = arm_->CD.lambda * adpt_imp_->estimateActAcc(
//       arm_->tcp->desired.get(), arm_->tcp->actual.get()) - (arm_->tcp->actual->force - arm_->tcp->desired->force);
//
//     }
//     else {
//       // IMP_command_force_ = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get());
//       IMP_command_force_ = arm_->CD.lambda * adpt_imp_->estimateActAcc(
// arm_->tcp->desired.get(), arm_->tcp->actual.get()) - arm_->tcp->actual->force;
//     }
//
//     IMP_command_force_[2] = IMP_command_force_[2] + experimentController->bais_force;
//
//     // arm_->tcp->commond->force = IMP_command_force_;
//
//
//     // IMP_command_force_ = arm_->CD.lambda * adpt_imp_->estimateActAcc(
//     //   arm_->tcp->desired.get(), arm_->tcp->actual.get())
//     // - arm_->tcp->actual->force
//     // + arm_->CD.lambda * adpt_imp_->HInverseMatrix() * external_target_wrench_ * 1.0;
//
//     // auto massM = model_->mass(current_state_);
//     // Eigen::Map<Eigen::Matrix<double, 7, 7>> Mq(massM.data());
//     // auto Mc = (arm_->Jtcp.J() * Mq.inverse() * arm_->Jtcp.J().transpose()).inverse();
//
//     command_torque = arm_->Jtcp.J().transpose() * IMP_command_force_;
//     arm_->computeNullTorque();
//     arm_->joint->commond->force = command_torque + arm_->nullTorqueCommand;
//     arm_->getCommand();
//     // ========== Impedance control computation ==========
//
//     // ========== Update impedance controller ==========
//     adpt_imp_->update(arm_->tcp->desired.get(), arm_->tcp->actual.get(),
//                       arm_->CD.lambda, arm_->Jtcp.J());
//
//     // ========== Update impedance controller ==========
//
//
//     // ========== Print status periodically ==========
//     // std::cout << "adpt_imp_ " << *adpt_imp_ << std::endl;
//     // std::cout << "target_K_ " << adpt_imp_->target_K_.transpose() << std::endl;
//     // std::cout << "target_K_ " << adpt_imp_->target_D_.transpose() << std::endl;
//     // std::cout << "target_K_ " << adpt_imp_->target_H_.transpose() << std::endl;
//     // std::cout << arm_id_ << "  arm_->joint->commond->force\n" << arm_->joint->commond->force.transpose() << std::endl;
//     //
//     // std::cout << arm_id_ << "  F_com: " << F_com.transpose() << std::endl;
//     // std::cout << arm_id_ << "  adpt_imp_->target_K_: " << adpt_imp_->target_K_.transpose() << std::endl;
//     // std::cout << arm_id_ << "  adpt_imp_->target_Kv_: " << adpt_imp_->target_Kv_.transpose() << std::endl;
//     // std::cout << arm_id_ << "  adpt_imp_->target_D_: " << adpt_imp_->target_D_.transpose() << std::endl;
//     // std::cout << arm_id_ << "  adpt_imp_->target_H66_: \n" << adpt_imp_->target_H66_ << std::endl;
//     // std::cout << arm_id_ << "  IMP_command_force_: " << IMP_command_force_.transpose() << std::endl;
//     // // std::cout << arm_id_ << "  arm_->CD.lambda * adpt_imp_->ap_.H.inverse(): \n" << arm_->CD.lambda * adpt_imp_->ap_.H.inverse() << std::endl;
//     //
//     // std::cout << arm_id_ << "  adpt_imp_: " << *adpt_imp_.get() << std::endl;
//
//     // std::cout << arm_id_ << "  adpt_imp_->K().head(3): " << adpt_imp_->K().head(3).transpose() << std::endl;
//     // std::cout << arm_names[i] << "  loop_counter  " << loop_counter << std::endl;
//     // std::cout << arm_id_ << "  arm.tcp->desired->position\n" << arm_->tcp->desired->position.T() << std::endl;
//     // std::cout << arm_id_ << "  arm.tcp->actual->position\n" << arm_->tcp->actual->position.T() << std::endl;
//     // std::cout << arm_id_ << "  arm.joint->actual->position\n" << arm_->joint->actual->position.transpose() << std::endl;
//     // std::cout << arm_id_ << "  arm.tcp->actual->position\n" << arm_->tcp->actual->position.T() << std::endl;
//     // std::cout << arm_id_ << "  arm.tcp->actual->force\n" << arm_->tcp->actual->force.transpose() << std::endl;
//     // std::cout << arm_id_ << "  IMP_command_force_[i]\n" << IMP_command_force_.transpose() << std::endl;
//     // std::cout << arm_names[i] << "  MPIC_command_force_[i]\n" << MPIC_command_force_[i].transpose() << std::endl;
//     // std::cout << arm_id_ << " external_target_wrench_: " << external_target_wrench_.transpose() << std::endl;
//     // ========== Print status periodically ==========
//
//     // ========== not need ==========
//     // change impedance
//     if (!varibale_impedance_active_ && control_start_Listener->mode > 0 && control_start_Listener->varibale_impedance_active_) {
//       varibale_impedance_active_ = true;
//       adpt_imp_->switchAlgorithm(VIC_algo_name);
//       RCLCPP_INFO(this->get_logger(), "Switched to constant impedance");
//     }
//     // ========== not need ==========
//
//     // if (loop_counter%1000 == 0) {
//     //   std::cout << "##########################################" << std::endl;
//     //   std::cout << arm_id_ << "  control_start_Listener->mode  " << control_start_Listener->mode << std::endl;
//     //   std::cout << arm_id_ << "  getCurrentAlgorithm  " << static_cast<int>(adpt_imp_->getCurrentAlgorithm()) << std::endl;
//     //   std::cout << arm_id_ << "  control_start_Listener->control_active_  " << control_start_Listener->control_active_ << std::endl;
//     // }
//
//     // ========== Control startup logic ==========!!!!!!!!!Different
//     if (control_start_Listener->mode == 0 && control_start_Listener->control_active_) {
//       // arm_->interface.start_control_loop();
//       std::cout << "franka control active" << std::endl;
//       generator_->start_control_loop();
//       control_start_Listener->mode = 1;
//       arm_->mode = 1;
//       // control_start_Listener->control_active_ = false;
//     }else if (control_start_Listener->mode == 1 && control_start_Listener->mode != 2 && control_start_Listener->get_next_point_flag()) {
//       CT->simEnterKeyPress();
//     }else if (control_start_Listener->mode == 1 && control_start_Listener->external_control_active_) {
//       std::cout << "external control active" << std::endl;
//       // control_start_Listener->external_control_active_ = false;
//       keyManager.stop();
//       control_start_Listener->mode = 2;
//       arm_->mode = 2;
//       external_target_pose_ = CT->MPC_trajectory[0].pose;
//     }
//     // ========== Control startup logic ==========
//
//     auto tempPose = arm_->tcp->actual->position.position_rpy();
//     record.pushEigen(record_tcp_actual_pose, &tempPose, timeStamp);
//     record.pushEigen(record_tcp_actual_vel, &arm_->tcp->actual->vel, timeStamp);
//     record.pushEigen(record_tcp_actual_force, &arm_->tcp->actual->force, timeStamp);
//
//     auto tempPose2 = arm_->tcp->desired->position.position_rpy();
//     record.pushEigen(record_tcp_desired_pose, &tempPose2, timeStamp);
//     record.pushEigen(record_tcp_desired_vel, &arm_->tcp->desired->vel, timeStamp);
//     record.pushEigen(record_tcp_desired_force, &arm_->tcp->desired->force, timeStamp);
//
//     record.pushEigen(record_stiffness, &adpt_imp_->K(), timeStamp);
//     record.pushEigen(record_damping, &adpt_imp_->D(), timeStamp);
//     record.pushEigen(record_Kv, &adpt_imp_->Kv_, timeStamp);
//     record.pushEigen(record_imp_inertia, &adpt_imp_->H(), timeStamp);
//     record.pushEigen(record_imp_inertia_66, &adpt_imp_->target_H66_, timeStamp);
//     record.pushEigen(record_actual_inertia_66, &arm_->CD.lambda, timeStamp);
//
//     record.pushEigen(record_tcp_command_torque, &arm_->tcp->commond->force, timeStamp);
//
//     auto temp_state = experimentController->getCurrentState();
//     record.pushData(record_exp_state, timeStamp,
//       &control_start_Listener->mode,
//       &temp_state
//       );
//
//     double desired_circle_vel = experimentController->getTargetVelocity().norm();
//     double circle_vel = std::sqrt(std::pow(arm_->tcp->actual->vel[0],2) + std::pow(arm_->tcp->actual->vel[2],2));
//     double circle_force = std::sqrt(std::pow(arm_->tcp->actual->force[0],2)
//       + std::pow(arm_->tcp->actual->force[2] + experimentController->bais_force,2));
//
//     auto temp_exp_data = experimentController->getExperimentData();
//     record.pushData(record_exp_data, timeStamp,
//       &temp_exp_data.elbowPosition[0],
//       &temp_exp_data.elbowPosition[1],
//       &temp_exp_data.elbowPosition[2],
//       &temp_exp_data.currentAngle,
//       &temp_exp_data.targetAngle,
//       &temp_exp_data.currentLap,
//       &temp_exp_data.movingUp,
//       &desired_circle_vel,
//       &circle_vel,
//       &circle_force
//       );
//
//     // Record::File_Handle record_exp_state = record.addDataFile(ns + "exp_state");
//     // Record::File_Handle record_exp_data = record.addDataFile(ns + "exp_data");
//
//     record.synchroDataDiffthread();
//
//     // ========== Rate limiting ==========
//       loop_counter++;
//       std::chrono::microseconds target_interval(1000000 / static_cast<int>(ros_rate_));
//       auto now = std::chrono::high_resolution_clock::now();
//       if (now < next_time_point) {
//           std::this_thread::sleep_until(next_time_point);
//           next_time_point += target_interval;
//       } else {
//           next_time_point = now + target_interval;
//       }
//       // std::cout << "  interval " << (std::chrono::high_resolution_clock::now() - start).count() / 1000000.0 << std::endl;
//       // std::cout << arm_names[0] << "  get_solve_time  " << mpic.get_solve_time() << std::endl;
//       start = std::chrono::high_resolution_clock::now();
//     // ========== Rate limiting ==========
//
//   }
//
//   RCLCPP_WARN(this->get_logger(), "Main shutdown.");
//
//   arm_->stop();
//
//   std::this_thread::sleep_for(std::chrono::milliseconds(100));
//
//   rclcpp::shutdown();
//
//   usleep(100000);
//
// }

bool ImpedanceInterface::readOnce() {
  return generator_->getCurrentState(current_state_);
}

void ImpedanceInterface::jointCommandsCb(const JointState &msg) const {}

void ImpedanceInterface::externalWrenchCb(const WrenchStamped &msg) const {
  if (!generator_) {
    return;
  }
  std::array<double, 6> external_wrench_to_simulate{};
  external_wrench_to_simulate[0] = -msg.wrench.force.x;
  external_wrench_to_simulate[1] = -msg.wrench.force.y;
  external_wrench_to_simulate[2] = -msg.wrench.force.z;
  external_wrench_to_simulate[3] = -msg.wrench.torque.x;
  external_wrench_to_simulate[4] = -msg.wrench.torque.y;
  external_wrench_to_simulate[5] = -msg.wrench.torque.z;
  generator_->setExternalWrenchToSimulate(external_wrench_to_simulate);
}

void ImpedanceInterface::cartesianPoseCommandsCb(const PoseStamped &msg) {
  if (!generator_) {
    return;
  }

  // // calculate the average action topic interval
  // auto current_timestamp = rclcpp::Time(msg.header.stamp, this->get_clock()->get_clock_type());
  // if(*last_action_timestamp_ != rclcpp::Time(0, 0, this->get_clock()->get_clock_type())){
  //   double interval = (current_timestamp.seconds() - last_action_timestamp_->seconds());
  //   action_intervals_->push_back(interval);
  //
  //   const size_t window_size_=10;
  //   if (action_intervals_->size() > window_size_){
  //     action_intervals_->erase(action_intervals_->begin());
  //   }
  //
  //   *avg_action_interval = std::accumulate(
  //           action_intervals_->begin(), action_intervals_->end(), 0.0) / action_intervals_->size();
  //   RCLCPP_INFO(this->get_logger(), "Average interval: %.6f seconds", *avg_action_interval);
  // }
  // *last_action_timestamp_ = current_timestamp;

  Eigen::Matrix4d external_target_transform;

  if (msg.header.frame_id == "tcp") {
    geometryPoseToEigenMatrix(msg.pose, external_target_transform);

    external_target_pose_ = external_target_transform;
    if (experiment_) {
      experiment_->setExternaTargetPose(external_target_pose_);
    }
    // std::cout << arm_id_ << " external external_target_pose_: \n" << external_target_pose_.T() << std::endl;
  } else {
    RCLCPP_ERROR(logger_, "Unknown pose frame id");
  }
}


void ImpedanceInterface::velocityCommandsCb(const geometry_msgs::msg::WrenchStamped &msg) {
  if (!generator_) {
    return;
  }

  if (msg.header.frame_id == "tcp") {
    external_target_velocity_(0) = msg.wrench.force.x;
    external_target_velocity_(1) = msg.wrench.force.y;
    external_target_velocity_(2) = msg.wrench.force.z;
    external_target_velocity_(3) = msg.wrench.torque.x;
    external_target_velocity_(4) = msg.wrench.torque.y;
    external_target_velocity_(5) = msg.wrench.torque.z;

    if (experiment_) {
      experiment_->setExternaTargetVelocity(external_target_velocity_);
    }
    // std::cout << arm_id_ << " external_target_velocity_: " << external_target_velocity_.transpose() << std::endl;
  }

  else {
    RCLCPP_ERROR(logger_, "Unknown wrench frame id");
  }

}

void ImpedanceInterface::wrenchCommandsCb(const geometry_msgs::msg::WrenchStamped &msg) {
  if (!generator_) {
    return;
  }

  if (msg.header.frame_id == "tcp") {
    external_target_wrench_(0) = msg.wrench.force.x;
    external_target_wrench_(1) = msg.wrench.force.y;
    external_target_wrench_(2) = msg.wrench.force.z;
    external_target_wrench_(3) = msg.wrench.torque.x;
    external_target_wrench_(4) = msg.wrench.torque.y;
    external_target_wrench_(5) = msg.wrench.torque.z;

    if (experiment_) {
      experiment_->setExternaTargetWrench(external_target_wrench_);
    }
    // std::cout << arm_id_ << " external_target_wrench_: " << external_target_wrench_.transpose() << std::endl;
  }

  else {
    RCLCPP_ERROR(logger_, "Unknown wrench frame id");
  }

}

//////////////////////////////////////////////////////////////////////////////

} // namespace minder1_franka_interface