// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include "minder1_franka_interface/motion_generator.hpp"

#include <minder1_franka_interface/control_interfaces.hpp>

namespace minder1_franka_interface {
JointBaseGenerator::JointBaseGenerator(
    const std::shared_ptr<franka::Robot> &robot,
    const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
    const std::vector<double> &discount_factors,
    const Eigen::VectorXd &home_position,
    const Eigen::Matrix4d &home_transform_matrix)
    : robot_(robot), model_(model), logger_(logger) {
  write_mutex_ = std::make_unique<std::mutex>();

  has_start_state_ = std::make_shared<bool>(false);

  // Create the joint trajectory generator and its params
  joint_motion_generator_ = std::make_shared<swift::Swift<kDOF>>(0.001);
  input_param_ = std::make_shared<swift::InputParameter<kDOF>>();
  output_param_ = std::make_shared<swift::OutputParameter<kDOF>>();

  discount_factors_ = std::make_shared<std::vector<double>>(discount_factors);
  assert(discount_factors_->size() == kDOF);

  home_position_ = std::make_shared<Eigen::VectorXd>(7);
  home_transform_matrix_ = std::make_shared<Eigen::Matrix4d>();
  *home_position_ = home_position;
  *home_transform_matrix_ = home_transform_matrix;

  for (size_t i = 0; i < kDOF; ++i) {
    if (discount_factors_->at(i) <= 0.0 || discount_factors_->at(i) > 1.0) {
      throw std::out_of_range("Discount factors must in (0, 1].");
    }
    input_param_->max_velocity[i] =
        discount_factors_->at(i) * kMaxJointVelocity[i];
    input_param_->max_acceleration[i] =
        discount_factors_->at(i) * kMaxJointAcceleration[i];
    input_param_->max_jerk[i] = discount_factors_->at(i) * kMaxJointJerk[i];
  }

  current_state_ = std::make_shared<franka::RobotState>();
  elapsed_time_ = std::make_shared<double>(0);

  joint_positions_cmd_ =
      std::make_shared<std::array<double, kDOF>>(current_state_->q_d);
  joint_velocities_cmd_ =
      std::make_shared<std::array<double, kDOF>>(current_state_->dq_d);
  joint_torques_cmd_ =
      std::make_shared<std::array<double, kDOF>>(current_state_->tau_J_d);
  freq_ = std::make_shared<double>(1000);

  initial_pose_matrix_ = std::make_shared<Eigen::Matrix4d>();

  twist_error_mean_filter_ = nullptr;
  twist_error_low_pass_filter_ = nullptr;
}

bool JointBaseGenerator::getCurrentState(franka::RobotState &state) const {
  if (!*has_start_state_) {
    return false;
  }

  state = *current_state_;
  return true;
}

void JointBaseGenerator::setTargetState(
    const std::array<double, kDOF> &target_positions) const {
  std::array<double, kDOF> target_velocity{};
  std::fill(target_velocity.begin(), target_velocity.end(), 0.0);

  setTargetState(target_positions, target_velocity);
}

void JointBaseGenerator::setTargetState(
    const std::array<double, kDOF> &target_positions,
    const std::array<double, kDOF> &target_velocities) const {
  if (!*has_start_state_) {
    RCLCPP_WARN(logger_,
                "The target state cannot be set without defined start states.");
    return;
  }

  // This check prevents the execution of similar high-frequency commands,
  // which can lead to vibrations in the robot.
  if (allClose(target_positions, input_param_->target_position, 0.02)) {
      input_param_->target_velocity.fill(0.0);
      input_param_->target_acceleration.fill(0.0);
    return;
  }

  input_param_->target_position = target_positions;
  input_param_->target_velocity = target_velocities;
  input_param_->target_acceleration.fill(0.0);
}

void JointBaseGenerator::setStartState(
    const franka::RobotState &robot_state) const {
  input_param_->current_position = robot_state.q_d;
  input_param_->current_velocity = robot_state.dq_d;
  input_param_->current_acceleration = robot_state.ddq_d;

  input_param_->target_position = robot_state.q_d;
  input_param_->target_velocity.fill(0);
  input_param_->target_acceleration.fill(0);

  frankaPoseArrayToEigenMatrix(robot_state.O_T_EE, *initial_pose_matrix_);

  *joint_positions_cmd_ = robot_state.q_d;
  *has_start_state_ = true;
}

std::array<double, kDOF> JointBaseGenerator::smoothPositionCommands(
    const std::array<double, kDOF> &positions) const {
  auto position_command = franka::JointPositions(positions);
  for (size_t i = 0; i < kDOF; i++) {
    position_command.q.at(i) = franka::lowpassFilter(
        1e-3, position_command.q.at(i), current_state_->q_d.at(i), 100.0);
  }
  // position_command.q = franka::limitRate(
  //     franka::computeUpperLimitsJointVelocity(current_state_->q_d),
  //     franka::computeLowerLimitsJointVelocity(current_state_->q_d),
  //     franka::kMaxJointAcceleration, franka::kMaxJointJerk,
  //     position_command.q, current_state_->q_d, current_state_->dq_d,
  //     current_state_->ddq_d);
  return position_command.q;
}

std::array<double, kDOF> JointBaseGenerator::smoothVelocityCommands(
    const std::array<double, kDOF> &velocities) const {
  auto velocity_command = franka::JointVelocities(velocities);
  velocity_command.dq = franka::limitRate(
      franka::computeUpperLimitsJointVelocity(current_state_->q_d),
      franka::computeLowerLimitsJointVelocity(current_state_->q_d),
      franka::kMaxJointAcceleration, franka::kMaxJointJerk, velocity_command.dq,
      current_state_->dq_d, current_state_->ddq_d);
  return velocity_command.dq;
}

std::array<double, kDOF> JointBaseGenerator::smoothEffortCommands(
    const std::array<double, kDOF> &efforts) const {
  auto torque_command = franka::Torques(efforts);
  torque_command.tau_J = franka::limitRate(
      franka::kMaxTorqueRate, torque_command.tau_J, current_state_->tau_J_d);
  return torque_command.tau_J;
}

void JointBaseGenerator::updateMotion(const franka::Duration &period) const {
  std::lock_guard lock(*write_mutex_);
  const unsigned long steps = std::max<unsigned long>(period.toMSec(), 1);
  std::array<double, kDOF> joint_position_cmds{};
  std::array<double, kDOF> joint_velocity_cmds{};
  for (unsigned long i = 0; i < steps; i++) {
    const auto result =
        joint_motion_generator_->update(*input_param_, *output_param_);
    if (result != swift::Working && result != swift::Finished) {
      if (result == swift::ErrorInvalidInput) {
        *has_start_state_ = false;
        return;
      } else if (result == swift::ErrorSynchronizationCalculation) {
        // This error is not severe, it indicates
        return;
      } else {
        throw std::runtime_error("Swift failed");
      }
    }
    joint_position_cmds = output_param_->new_position;
    joint_velocity_cmds = output_param_->new_velocity;
    output_param_->pass_to_input(*input_param_);
  }
  *joint_positions_cmd_ = smoothPositionCommands(joint_position_cmds);
  *joint_velocities_cmd_ = smoothVelocityCommands(joint_velocity_cmds);
}

bool JointBaseGenerator::setJointDiscountFactors(
    const std::array<double, kDOF> &max_velocity_discounts,
    const std::array<double, kDOF> &max_acceleration_discounts,
    const std::array<double, kDOF> &max_jerk_discounts) const {
  if (write_mutex_->try_lock()) {
    for (size_t i = 0; i < kDOF; ++i) {
      discount_factors_->at(i) = max_velocity_discounts[i];
      input_param_->max_velocity[i] =
          max_velocity_discounts[i] * kMaxJointVelocity[i];
      input_param_->max_acceleration[i] =
          max_acceleration_discounts[i] * kMaxJointAcceleration[i];
      input_param_->max_jerk[i] = max_jerk_discounts[i] * kMaxJointJerk[i];
    }
    write_mutex_->unlock();
    return true;
  }
  return false;
}

//////////////////////////////////////////////////////////////////////////////

JointPositionsMotionGenerator::JointPositionsMotionGenerator(
    const std::shared_ptr<franka::Robot> &robot,
    const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
    const std::vector<double> &discount_factors,
    const Eigen::VectorXd &home_position,
    const Eigen::Matrix4d &home_transform_matrix)
    : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix) {}

franka::JointPositions JointPositionsMotionGenerator::controlCallback(
    const franka::RobotState &robot_state,
    const franka::Duration &period) const {
  if (!rclcpp::ok()) {
    throw franka::ControlException("shutdown");
  }

  *current_state_ = robot_state;
  *elapsed_time_ += period.toSec();

  if (!*has_start_state_) {
    setStartState(*current_state_);
  }

  updateMotion(period);
  return *joint_positions_cmd_;
}

bool JointPositionsMotionGenerator::control() {
  try {
    robot_->control(
        [this](const franka::RobotState &robot_state,
               const franka::Duration &period) -> franka::JointPositions {
          return this->controlCallback(robot_state, period);
        });
  } catch (const franka::Exception &e) {
    if (std::string(e.what()) != "shutdown") {
      RCLCPP_WARN(logger_, "Franka exception thrown: %s", e.what());
      RCLCPP_WARN(logger_, "Current joint positions:");
      logArrayLike(logger_, current_state_->q);
      try {
        robot_->automaticErrorRecovery();
        *has_start_state_ = false;
        return true;
      } catch (const franka::Exception &e_final) {
        RCLCPP_ERROR(logger_,
                     "Exception thrown during automatic error recovery %s",
                     e_final.what());
      }
    }
  }
  return false;
}

///////////////////////////////////////////////////////////////////////////////

JointVelocitiesMotionGenerator::JointVelocitiesMotionGenerator(
    const std::shared_ptr<franka::Robot> &robot,
    const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
    const std::vector<double> &discount_factors,
    const Eigen::VectorXd &home_position,
    const Eigen::Matrix4d &home_transform_matrix)
    : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix) {}

franka::JointVelocities JointVelocitiesMotionGenerator::controlCallback(
    const franka::RobotState &robot_state,
    const franka::Duration &period) const {
  if (!rclcpp::ok()) {
    throw franka::ControlException("shutdown");
  }

  *current_state_ = robot_state;
  *elapsed_time_ += period.toSec();

  if (!*has_start_state_) {
    setStartState(*current_state_);
  }

  updateMotion(period);
  return *joint_velocities_cmd_;
}

bool JointVelocitiesMotionGenerator::control() {
  try {
    robot_->control(
        [this](const franka::RobotState &robot_state,
               const franka::Duration &period) -> franka::JointVelocities {
          return this->controlCallback(robot_state, period);
        });
  } catch (const franka::Exception &e) {
    if (std::string(e.what()) != "shutdown") {
      if (hasSubString(e.what(), "discontinuity")) {
        RCLCPP_WARN(logger_, "Franka exception thrown: %s", e.what());
        try {
          robot_->automaticErrorRecovery();
          *has_start_state_ = false;
          return true;
        } catch (const franka::Exception &e_final) {
          RCLCPP_ERROR(logger_,
                       "Exception thrown during automatic error recovery %s",
                       e_final.what());
        }
      }
      RCLCPP_ERROR(logger_, "Franka exception thrown: %s", e.what());
      RCLCPP_WARN(logger_, "Joint position commands:");
      logArrayLike(logger_, *joint_positions_cmd_);
      RCLCPP_WARN(logger_, "Joint velocity commands:");
      logArrayLike(logger_, *joint_velocities_cmd_);
    }
  }
  return false;
}

///////////////////////////////////////////////////////////////////////////////

JointTorquesControlGenerator::JointTorquesControlGenerator(
    const std::shared_ptr<franka::Robot> &robot,
    const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
    const std::vector<double> &discount_factors,
    const Eigen::VectorXd &home_position,
    const Eigen::Matrix4d &home_transform_matrix)
    : JointBaseGenerator(robot, model, logger, discount_factors,home_position, home_transform_matrix) {
  // TODO create a server to set k_gains, d_gains and make this to be false.
  is_zero_force_control_ = std::make_shared<bool>(true);

  k_gains_ = std::make_shared<Eigen::Array<double, kDOF, 1>>();
  *k_gains_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  d_gains_ = std::make_shared<Eigen::Array<double, kDOF, 1>>();
  *d_gains_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  RCLCPP_INFO_STREAM(logger_, "K gains set as: " << k_gains_->transpose());
  RCLCPP_INFO_STREAM(logger_, "D gains set as: " << d_gains_->transpose());

  max_external_wrench_ = std::make_shared<Eigen::Matrix<double, 6, 1>>();
  *max_external_wrench_ << 30, 30, 30, 10, 10, 10;

  tau_coulomb_ = std::make_shared<Eigen::Matrix<double, kDOF, 1>>();
  *tau_coulomb_ << 0, 0, 0, 0, 0.25, 0.25, 0.2;

  has_external_wrench_to_simulate_ = std::make_shared<bool>(false);
  external_wrench_to_simulate_ = std::make_shared<std::array<double, 6>>();

  start_time_ = std::make_shared<std::chrono::steady_clock::time_point>(
      std::chrono::steady_clock::now());
}

franka::Torques JointTorquesControlGenerator::controlCallback(
    const franka::RobotState &robot_state,
    const franka::Duration &period) const {
  if (!rclcpp::ok()) {
    throw franka::ControlException("shutdown");
  }

  *current_state_ = robot_state;
  *elapsed_time_ += period.toSec();

  if (!*has_start_state_) {
    setStartState(*current_state_);
  }

  if (!*is_zero_force_control_) {
    updateMotion(period);
  }

  updateControl(robot_state);
  return *joint_torques_cmd_;
}

void JointTorquesControlGenerator::updateControl(
    const franka::RobotState &robot_state) const {
  Eigen::VectorXd tau_task(kDOF), tau_friction(kDOF), tau_sim_external(kDOF);
  Eigen::VectorXd tau_fence(kDOF);
  Eigen::VectorXd tau_cmd(kDOF);

  if (*is_zero_force_control_) {
    tau_task.setZero();
  } else {
    const Eigen::Array<double, kDOF, 1> q(robot_state.q.data());
    const Eigen::Array<double, kDOF, 1> dq(robot_state.dq.data());
    const Eigen::Array<double, kDOF, 1> q_d(joint_positions_cmd_->data());
    tau_task << *k_gains_ * (q_d - q) - *d_gains_ * dq;
  }

  if (*is_zero_force_control_ && *has_external_wrench_to_simulate_) {
    std::array<double, 42> J_array =
        model_->bodyJacobian(franka::Frame::kStiffness, robot_state);
    Eigen::Map<Eigen::Matrix<double, 6, 7>> J_matrix(J_array.data());
    Eigen::Matrix<double, 7, 6> JT = J_matrix.transpose();

    const Eigen::Map<const Eigen::Matrix<double, 6, 1>> wrench(
        external_wrench_to_simulate_->data());

    const auto clamped_wrench =
        wrench.cwiseMax(-*max_external_wrench_).cwiseMin(*max_external_wrench_);

    if (clamped_wrench != wrench) {
      RCLCPP_INFO_STREAM(logger_, "\n" << wrench.transpose());
      RCLCPP_INFO_STREAM(logger_, "\n" << clamped_wrench.transpose());
      RCLCPP_INFO_STREAM(logger_, "------------");
    }

    tau_sim_external = 0.8 * JT * wrench;
    // for (int i = 0; i < kDOF; ++i) {
    //   if (joint_torques.data()[i] > 3.0 || joint_torques.data()[i] < -3.0) {
    //     RCLCPP_INFO_STREAM(logger_, "\n" << i << ": " << joint_torques);
    //     break;
    //   }
    // }

    // Eigen::Matrix<double, 6, 1> wrench_to_check = J_matrix * joint_torques;
    // if (fabs(wrench_to_check[0]) > 3 || fabs(wrench_to_check[1]) > 3 ||
    //     fabs(wrench_to_check[2]) > 3) {
    //   RCLCPP_INFO_STREAM(logger_, wrench_to_check);
    // }
  } else {
    tau_sim_external.setZero();
  }

  tau_friction.setZero();
  for (int i = 0; i < kDOF; ++i) {
    // Friction compensation
    if (robot_state.dq[i] > 0.005) {
      tau_friction(i) += (*tau_coulomb_)(i);
    } else if (robot_state.dq.back() < -0.005) {
      tau_friction(i) -= (*tau_coulomb_)(i);
    }
  }

  // If the joint is approaching to the limit, apply a reverse torque to it
  tau_fence.setZero();
  for (int i = 0; i < kDOF; ++i) {
    if (robot_state.q[i] > kMaxQ[i] - kFenceMargin) {
      tau_fence(i) -= kFenceTorques[i];
    }
    if (robot_state.q[i] < kMinQ[i] + kFenceMargin) {
      tau_fence(i) += kFenceTorques[i];
    }
  }

  std::array<double, kDOF> coriolis_array = model_->coriolis(robot_state);
  Eigen::Array<double, kDOF, 1> coriolis(coriolis_array.data());

  tau_cmd << tau_task + tau_sim_external + tau_friction + tau_fence +
                 coriolis.matrix();
  std::array<double, kDOF> tau_cmd_array{};

  std::copy(tau_cmd.cbegin(), tau_cmd.cend(), tau_cmd_array.begin());
  *joint_torques_cmd_ = smoothEffortCommands(tau_cmd_array);
}

bool JointTorquesControlGenerator::control() {
  try {
    robot_->control([this](const franka::RobotState &robot_state,
                           const franka::Duration &period) -> franka::Torques {
      return this->controlCallback(robot_state, period);
    });
  } catch (const franka::Exception &e) {
    if (std::string(e.what()) != "shutdown") {
      RCLCPP_WARN(logger_, "Franka exception thrown: %s", e.what());
      RCLCPP_WARN(logger_, "Current joint positions:");
      logArrayLike(logger_, current_state_->q);
      RCLCPP_WARN(logger_, "Joint torque commands:");
      logArrayLike(logger_, *joint_torques_cmd_);
      try {
        robot_->automaticErrorRecovery();
        *has_start_state_ = false;
        return true;
      } catch (const franka::Exception &e_final) {
        RCLCPP_ERROR(logger_,
                     "Exception thrown during automatic error recovery %s",
                     e_final.what());
      }
    }
  }
  return false;
}

void JointTorquesControlGenerator::setExternalWrenchToSimulate(
    const std::array<double, 6> &wrench_array) {
  if (!*has_start_state_) {
    RCLCPP_WARN(
        logger_,
        "The external wrench cannot be set without defined start states.");
    return;
  }

  if (!*has_external_wrench_to_simulate_) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 10) {
      RCLCPP_DEBUG(logger_, "Do not set external wrench within the first 10 "
                            "seconds of program start.");
      return;
    }
    RCLCPP_INFO_ONCE(logger_, "External wrench simulation activated");
  }

  *external_wrench_to_simulate_ = wrench_array;
  *has_external_wrench_to_simulate_ = true;
}

///////////////////////////////////////////////////////////////////////////////

CartesianImpedanceNSPControlGenerator::CartesianImpedanceNSPControlGenerator(
  const std::shared_ptr<franka::Robot> &robot,
  const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
  const std::vector<double> &discount_factors,
  const Eigen::VectorXd &home_position,
  const Eigen::Matrix4d &home_transform_matrix,
  const bool &use_mass_matrix,
  const bool &use_nsp_manipulation_optimization,
  const bool &use_nsp_static_position_optimization,
  const std::array<double, 2> &cartesian_stiffness,
  const std::string &nsp_type,
  const std::array<double, 3> &motion_planner_pid_vel,
  const std::array<double, 3> &motion_planner_pid_acc,
  const bool &use_external_wrench_to_simulate,
  const bool &use_tracking_mode)
  : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix){
  const double translational_stiffness = cartesian_stiffness[0];
  const double rotational_stiffness = cartesian_stiffness[1];
  stiffness = std::make_shared<Eigen::MatrixXd>(6,6);
  stiffness->setZero();
  stiffness->topLeftCorner(3,3) << translational_stiffness*Eigen::MatrixXd::Identity(3,3);
  stiffness->bottomRightCorner(3,3) << rotational_stiffness*Eigen::MatrixXd::Identity(3,3);
  damping = std::make_shared<Eigen::MatrixXd>(6,6);
  damping->setZero();
  damping->topLeftCorner(3,3) << 2.0 * sqrt(translational_stiffness)
                                                 * Eigen::MatrixXd::Identity(3,3);
  damping->bottomRightCorner(3,3) << 2.0 * sqrt(rotational_stiffness)
                                               * Eigen::MatrixXd::Identity(3,3);
  residual_mass = std::make_shared<Eigen::Matrix<double, kDOF, 1>>();
  std::vector<double> residual_mass_vector{0.0, 0.0, 0.0, 0.0, 0.1, 0.5, 0.5};
  *residual_mass << Eigen::Map<const Eigen::Matrix<double, 7, 1>>(residual_mass_vector.data());

  has_target_transformation_matrix_to_regulate = std::make_shared<bool>(false);
  target_transformation_matrix_to_regulate_ = std::make_shared<Eigen::Matrix4d>();

  prev_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  cmd_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  tau_task_ = std::make_shared<Eigen::VectorXd>(kDOF);
  *prev_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *cmd_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *tau_task_ << 0, 0, 0, 0, 0, 0, 0;
  start_time_ = std::make_shared<std::chrono::steady_clock::time_point>(
    std::chrono::steady_clock::now());

  control_error_ = std::make_shared<std::array<double, 4>>();
  *control_error_ = {0.0, 0.0, 0.0, 0.0};

  energy_estimator_information = std::make_shared<std::array<double, 4>>();
  *energy_estimator_information = {0.0, 0.0, 0.0, 0.0};

  nullSpace = std::make_shared<Eigen::Matrix<double, kDOF, kDOF>>();
  lambda_pos_ = std::make_shared<Eigen::Matrix<double, 3, 3>>();
  lambda_ori_ = std::make_shared<Eigen::Matrix<double, 3, 3>>();

  use_mass_matrix_ = use_mass_matrix;
  use_nsp_manipulation_optimization_ = use_nsp_manipulation_optimization;
  use_nsp_static_position_optimization_ = use_nsp_static_position_optimization;
  nsp_type_ = nsp_type;

  mtx_= std::make_shared<std::mutex>();

  motion_planner_pid_vel_ = std::make_shared<std::array<double, 3>>();
  *motion_planner_pid_vel_ = motion_planner_pid_vel;
  motion_planner_pid_acc_ = std::make_shared<std::array<double, 3>>();
  *motion_planner_pid_acc_ = motion_planner_pid_acc;

  cartesian_motion_planner_ = std::make_shared<CartesianMotionPlanner>(
    motion_planner_pid_vel,
    motion_planner_pid_acc,
    logger,
    model);
  speed_factor_ = std::make_shared<double>(1.0);
  cartesian_motion_output_ = std::make_shared<CartesianMotionOutput>();
  admittance_controller_ = nullptr;
  use_admittance_controller_ = std::make_shared<bool>(false);

  desired_force_ = std::make_shared<Eigen::Vector3d>();
  desired_torque_ = std::make_shared<Eigen::Vector3d>();
  external_force_ = std::make_shared<Eigen::Vector3d>();
  external_torque_ = std::make_shared<Eigen::Vector3d>();
  desired_force_->setZero();
  desired_torque_->setZero();
  external_force_->setZero();
  external_torque_->setZero();
  external_wrench_to_simulate_ = std::make_shared<std::array<double, 6>>();

  has_desired_wrench_to_follow_ = std::make_shared<bool>(false);
  has_external_wrench_ = std::make_shared<bool>(false);
  has_external_wrench_to_simulate_ = std::make_shared<bool>(false);
  use_external_wrench_to_simulate_ = std::make_shared<bool>(use_external_wrench_to_simulate);
  admittance_controller_output_ = std::make_shared<AdmittanceControllerOutput>();

  ka_ = std::make_shared<std::array<double, 6>>();
  ba_ = std::make_shared<std::array<double, 6>>();
  ma_ = std::make_shared<std::array<double, 6>>();

  is_in_active_mode_ = false;
  is_mode_switch_ = std::make_shared<bool>(true);
  pause_admittance_controller_ = std::make_shared<bool>();
  use_tracking_mode_ = use_tracking_mode;

  energy_tank_interface_ = nullptr;
  reliability_ = nullptr;
  has_reliability_received_ = nullptr;

  estimate_energy_tank_ = false;

  twist_error_mean_filter_ = std::make_shared<MeanFilter>(mean_filter_window_size, 6, logger_);
  twist_error_low_pass_filter_ = std::make_shared<LowPassFilter>(
    cutoff_freq,
    1/cutoff_freq,
    6,
    logger_);
}


CartesianImpedanceNSPControlGenerator::CartesianImpedanceNSPControlGenerator(
  const std::shared_ptr<franka::Robot> &robot,
  const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
  const std::vector<double> &discount_factors,
  const Eigen::VectorXd &home_position,
  const Eigen::Matrix4d &home_transform_matrix,
  const bool &use_mass_matrix,
  const bool &use_nsp_manipulation_optimization,
  const bool &use_nsp_static_position_optimization,
  const std::array<double, 2> &cartesian_stiffness,
  const std::string &nsp_type,
  const std::array<double, 3> &motion_planner_pid_vel,
  const std::array<double, 3> &motion_planner_pid_acc,
  const std::shared_ptr<AdmittanceController> &admittance_controller,
  const bool &use_external_wrench_to_simulate,
  const bool &use_tracking_mode,
  const bool &estimate_energy_tank)
  : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix),
    estimate_energy_tank_(estimate_energy_tank),
    admittance_controller_(admittance_controller){
  const double translational_stiffness = cartesian_stiffness[0];
  const double rotational_stiffness = cartesian_stiffness[1];
  stiffness = std::make_shared<Eigen::MatrixXd>(6,6);
  stiffness->setZero();
  stiffness->topLeftCorner(3,3) << translational_stiffness*Eigen::MatrixXd::Identity(3,3);
  stiffness->bottomRightCorner(3,3) << rotational_stiffness*Eigen::MatrixXd::Identity(3,3);
  damping = std::make_shared<Eigen::MatrixXd>(6,6);
  damping->setZero();
  damping->topLeftCorner(3,3) << 2.0 * sqrt(translational_stiffness)
                                                 * Eigen::MatrixXd::Identity(3,3);
  damping->bottomRightCorner(3,3) << 2.0 * sqrt(rotational_stiffness)
                                               * Eigen::MatrixXd::Identity(3,3);
  residual_mass = std::make_shared<Eigen::Matrix<double, kDOF, 1>>();
  std::vector<double> residual_mass_vector{0.0, 0.0, 0.0, 0.0, 0.1, 0.5, 0.5};
  *residual_mass << Eigen::Map<const Eigen::Matrix<double, 7, 1>>(residual_mass_vector.data());

  has_target_transformation_matrix_to_regulate = std::make_shared<bool>(false);
  target_transformation_matrix_to_regulate_ = std::make_shared<Eigen::Matrix4d>();

  prev_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  cmd_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  tau_task_ = std::make_shared<Eigen::VectorXd>(kDOF);
  *prev_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *cmd_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *tau_task_ << 0, 0, 0, 0, 0, 0, 0;

  start_time_ = std::make_shared<std::chrono::steady_clock::time_point>(
    std::chrono::steady_clock::now());

  control_error_ = std::make_shared<std::array<double, 4>>();
  *control_error_ = {0.0, 0.0, 0.0, 0.0};

  energy_estimator_information = std::make_shared<std::array<double, 4>>();
  *energy_estimator_information = {0.0, 0.0, 0.0, 0.0};

  nullSpace = std::make_shared<Eigen::Matrix<double, kDOF, kDOF>>();
  lambda_pos_ = std::make_shared<Eigen::Matrix<double, 3, 3>>();
  lambda_ori_ = std::make_shared<Eigen::Matrix<double, 3, 3>>();

  use_mass_matrix_ = use_mass_matrix;
  use_nsp_manipulation_optimization_ = use_nsp_manipulation_optimization;
  use_nsp_static_position_optimization_ = use_nsp_static_position_optimization;
  nsp_type_ = nsp_type;

  mtx_= std::make_shared<std::mutex>();

  motion_planner_pid_vel_ = std::make_shared<std::array<double, 3>>();
  *motion_planner_pid_vel_ = motion_planner_pid_vel;
  motion_planner_pid_acc_ = std::make_shared<std::array<double, 3>>();
  *motion_planner_pid_acc_ = motion_planner_pid_acc;

  cartesian_motion_planner_ = std::make_shared<CartesianMotionPlanner>(
    motion_planner_pid_vel,
    motion_planner_pid_acc,
    logger,
    model);
  speed_factor_ = std::make_shared<double>(1.0);
  cartesian_motion_output_ = std::make_shared<CartesianMotionOutput>();
  use_admittance_controller_ = std::make_shared<bool>(true);

  desired_force_ = std::make_shared<Eigen::Vector3d>();
  desired_torque_ = std::make_shared<Eigen::Vector3d>();
  external_force_ = std::make_shared<Eigen::Vector3d>();
  external_torque_ = std::make_shared<Eigen::Vector3d>();
  desired_force_->setZero();
  desired_torque_->setZero();
  external_force_->setZero();
  external_torque_->setZero();
  external_wrench_to_simulate_ = std::make_shared<std::array<double, 6>>();

  has_desired_wrench_to_follow_ = std::make_shared<bool>(false);
  has_external_wrench_ = std::make_shared<bool>(false);
  has_external_wrench_to_simulate_ = std::make_shared<bool>(false);
  admittance_controller_output_ = std::make_shared<AdmittanceControllerOutput>();
  use_external_wrench_to_simulate_ = std::make_shared<bool>(use_external_wrench_to_simulate);

  ka_ = std::make_shared<std::array<double, 6>>();
  ba_ = std::make_shared<std::array<double, 6>>();
  ma_ = std::make_shared<std::array<double, 6>>();
  admittance_controller_->get_parameter(*ma_, *ba_, *ka_);

  is_in_active_mode_ = false;
  is_mode_switch_ = std::make_shared<bool>(true);

  std::array<double, kDOF> home_position_array;
  for(int i = 0; i < kDOF; i++){
      home_position_array[i] = (*home_position_)[i];
  }
  pause_admittance_controller_ = std::make_shared<bool>(false);
  use_tracking_mode_ = use_tracking_mode;

  energy_tank_interface_ = nullptr;
  reliability_ = nullptr;
  has_reliability_received_ = nullptr;
  twist_error_mean_filter_ = std::make_shared<MeanFilter>(mean_filter_window_size, 6, logger_);
  twist_error_low_pass_filter_ = std::make_shared<LowPassFilter>(
    cutoff_freq,
    1/cutoff_freq,
    6,
    logger_);
}

CartesianImpedanceNSPControlGenerator::CartesianImpedanceNSPControlGenerator(
  const std::shared_ptr<franka::Robot> &robot,
  const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
  const std::vector<double> &discount_factors,
  const Eigen::VectorXd &home_position,
  const Eigen::Matrix4d &home_transform_matrix,
  const bool &use_mass_matrix,
  const bool &use_nsp_manipulation_optimization,
  const bool &use_nsp_static_position_optimization,
  const std::array<double, 2> &cartesian_stiffness,
  const std::string &nsp_type,
  const std::array<double, 3> &motion_planner_pid_vel,
  const std::array<double, 3> &motion_planner_pid_acc,
  const std::shared_ptr<AdmittanceController> &admittance_controller,
  const bool &use_external_wrench_to_simulate,
  const bool &use_tracking_mode,
  const std::shared_ptr<EnergyTank> &energy_tank_interface,
  const bool &estimate_energy_tank)
  : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix),
    estimate_energy_tank_(estimate_energy_tank),
    admittance_controller_(admittance_controller),
    energy_tank_interface_(energy_tank_interface){
  const double translational_stiffness = cartesian_stiffness[0];
  const double rotational_stiffness = cartesian_stiffness[1];
  stiffness = std::make_shared<Eigen::MatrixXd>(6,6);
  stiffness->setZero();
  stiffness->topLeftCorner(3,3) << translational_stiffness*Eigen::MatrixXd::Identity(3,3);
  stiffness->bottomRightCorner(3,3) << rotational_stiffness*Eigen::MatrixXd::Identity(3,3);
  damping = std::make_shared<Eigen::MatrixXd>(6,6);
  damping->setZero();
  damping->topLeftCorner(3,3) << 2.0 * sqrt(translational_stiffness)
                                                 * Eigen::MatrixXd::Identity(3,3);
  damping->bottomRightCorner(3,3) << 2.0 * sqrt(rotational_stiffness)
                                               * Eigen::MatrixXd::Identity(3,3);
  residual_mass = std::make_shared<Eigen::Matrix<double, kDOF, 1>>();
  std::vector<double> residual_mass_vector{0.0, 0.0, 0.0, 0.0, 0.1, 0.5, 0.5};
  *residual_mass << Eigen::Map<const Eigen::Matrix<double, 7, 1>>(residual_mass_vector.data());

  has_target_transformation_matrix_to_regulate = std::make_shared<bool>(false);
  target_transformation_matrix_to_regulate_ = std::make_shared<Eigen::Matrix4d>();

  prev_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  cmd_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  tau_task_ = std::make_shared<Eigen::VectorXd>(kDOF);
  *prev_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *cmd_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *tau_task_ << 0, 0, 0, 0, 0, 0, 0;

  start_time_ = std::make_shared<std::chrono::steady_clock::time_point>(
    std::chrono::steady_clock::now());

  control_error_ = std::make_shared<std::array<double, 4>>();
  *control_error_ = {0.0, 0.0, 0.0, 0.0};

  energy_estimator_information = std::make_shared<std::array<double, 4>>();
  *energy_estimator_information = {0.0, 0.0, 0.0, 0.0};

  nullSpace = std::make_shared<Eigen::Matrix<double, kDOF, kDOF>>();
  lambda_pos_ = std::make_shared<Eigen::Matrix<double, 3, 3>>();
  lambda_ori_ = std::make_shared<Eigen::Matrix<double, 3, 3>>();

  use_mass_matrix_ = use_mass_matrix;
  use_nsp_manipulation_optimization_ = use_nsp_manipulation_optimization;
  use_nsp_static_position_optimization_ = use_nsp_static_position_optimization;
  nsp_type_ = nsp_type;

  mtx_= std::make_shared<std::mutex>();

  motion_planner_pid_vel_ = std::make_shared<std::array<double, 3>>();
  *motion_planner_pid_vel_ = motion_planner_pid_vel;
  motion_planner_pid_acc_ = std::make_shared<std::array<double, 3>>();
  *motion_planner_pid_acc_ = motion_planner_pid_acc;

  cartesian_motion_planner_ = std::make_shared<CartesianMotionPlanner>(
    motion_planner_pid_vel,
    motion_planner_pid_acc,
    logger,
    model);
  speed_factor_ = std::make_shared<double>(1.0);
  cartesian_motion_output_ = std::make_shared<CartesianMotionOutput>();
  use_admittance_controller_ = std::make_shared<bool>(true);

  desired_force_ = std::make_shared<Eigen::Vector3d>();
  desired_torque_ = std::make_shared<Eigen::Vector3d>();
  external_force_ = std::make_shared<Eigen::Vector3d>();
  external_torque_ = std::make_shared<Eigen::Vector3d>();
  desired_force_->setZero();
  desired_torque_->setZero();
  external_force_->setZero();
  external_torque_->setZero();
  external_wrench_to_simulate_ = std::make_shared<std::array<double, 6>>();

  has_desired_wrench_to_follow_ = std::make_shared<bool>(false);
  has_external_wrench_ = std::make_shared<bool>(false);
  has_external_wrench_to_simulate_ = std::make_shared<bool>(false);
  admittance_controller_output_ = std::make_shared<AdmittanceControllerOutput>();
  use_external_wrench_to_simulate_ = std::make_shared<bool>(use_external_wrench_to_simulate);

  ka_ = std::make_shared<std::array<double, 6>>();
  ba_ = std::make_shared<std::array<double, 6>>();
  ma_ = std::make_shared<std::array<double, 6>>();
  admittance_controller_->get_parameter(*ma_, *ba_, *ka_);

  is_in_active_mode_ = false;
  is_mode_switch_ = std::make_shared<bool>(true);

  std::array<double, kDOF> home_position_array;
  for(int i = 0; i < kDOF; i++){
      home_position_array[i] = (*home_position_)[i];
  }
  pause_admittance_controller_ = std::make_shared<bool>(false);
  use_tracking_mode_ = use_tracking_mode;

  reliability_ = std::make_shared<double>();
  has_reliability_received_ = std::make_shared<bool>(false);

  twist_error_mean_filter_ = std::make_shared<MeanFilter>(mean_filter_window_size, 6, logger_);
  twist_error_low_pass_filter_ = std::make_shared<LowPassFilter>(
    cutoff_freq,
    1/cutoff_freq,
    6,
    logger_);
}

franka::Torques CartesianImpedanceNSPControlGenerator::controlCallback(
  const franka::RobotState &robot_state,
  const franka::Duration &period) const {
  if (!rclcpp::ok()) {
    throw franka::ControlException("shutdown");
  }

  *current_state_ = robot_state;
  *elapsed_time_ += period.toSec();

  // reset the system when mode changes
  if(*is_mode_switch_){
      // reset
      *has_start_state_ = false;
      *is_mode_switch_ = false;
      cartesian_motion_planner_->reset();
      if(*use_admittance_controller_ && admittance_controller_){
          admittance_controller_->reset();
      }
      // set start state
      if (!*has_start_state_) {
          setStartState(*current_state_);
      }
      if (!cartesian_motion_planner_->isReady()) {
          cartesian_motion_planner_->setStartState(*current_state_);
      }
      // set home transform matrix
      if(!is_in_active_mode_){
          if (!cartesian_motion_planner_->setGoalState(
                  *home_transform_matrix_,
                  0.025,
                  0.07)) {
              RCLCPP_WARN(logger_, "Failed to set goal state.");
          }
          if(*use_admittance_controller_ && admittance_controller_){
              *pause_admittance_controller_ = true;
          }
      }else{
          if(*use_admittance_controller_ && admittance_controller_){
              *pause_admittance_controller_ = false;
          }
      }
  }
  if (!*has_start_state_) {
      setStartState(*current_state_);
  }

  if (!cartesian_motion_planner_->isReady()) {
      cartesian_motion_planner_->setStartState(*current_state_);
  }

  updateControl(robot_state);

  return *joint_torques_cmd_;
}

void CartesianImpedanceNSPControlGenerator::updateControl(const franka::RobotState &robot_state) const{
  Eigen::Affine3d target_m;
  Eigen::VectorXd tau_fence(kDOF);
  Eigen::VectorXd tau_task(kDOF);
  Eigen::VectorXd tau_d(kDOF);
  Eigen::VectorXd nsp_torque(kDOF);
  tau_fence.setZero();
  tau_task.setZero();
  tau_d.setZero();
  nsp_torque.setZero();
  Eigen::Vector3d position_r;
  Eigen::Quaterniond orientation_r;
  Eigen::Vector3d linear_velocity_r;
  Eigen::Vector3d angular_velocity_r;
  Eigen::Vector3d linear_acceleration_r;
  Eigen::Vector3d angular_acceleration_r;
  Eigen::Vector3d position_d;
  Eigen::Quaterniond orientation_d;
  Eigen::Vector3d linear_velocity_d;
  Eigen::Vector3d angular_velocity_d;
  Eigen::Vector3d linear_acceleration_d;
  Eigen::Vector3d angular_acceleration_d;
  // ---Obtain the reference pose--- //
  // Judge whether the energy tank regulation is used
  if (energy_tank_interface_ != nullptr &&
      admittance_controller_ != nullptr &&
      *use_admittance_controller_ &&
      !*pause_admittance_controller_) {
    double twist_coefficient = 1.0;
    // update speed_factor_
    if (energy_tank_interface_->get_twist_coefficient(twist_coefficient)) {
      *speed_factor_ = twist_coefficient;
    }
  }
  //update cartesian_motion_planner with the updated speed_factor_
  if (!cartesian_motion_planner_->update(*speed_factor_)) {
    RCLCPP_WARN(logger_, "Update motion failed. Keep current pose.");
  }
  // get cartesian motion planner output
  if (cartesian_motion_planner_->getOutput(*cartesian_motion_output_)) {
    position_r = cartesian_motion_output_->currentP;
    orientation_r = cartesian_motion_output_->currentQ.normalized();
    linear_velocity_r = *speed_factor_ * cartesian_motion_output_->currentV;
    angular_velocity_r = *speed_factor_ * cartesian_motion_output_->currentW;
    linear_acceleration_r = cartesian_motion_output_->currentAV;
    angular_acceleration_r = cartesian_motion_output_->currentAW;
    RCLCPP_INFO_ONCE(logger_, "Use motion planner.");
  }
  else {
    // Set the default target pose as the initial pose
    RCLCPP_WARN(logger_, "Get cartesian motion output failed. Keep current pose.");
    target_m.matrix() = *initial_pose_matrix_;
    position_r = target_m.translation();
    orientation_r = Eigen::Quaterniond(target_m.rotation()).normalized();
    linear_velocity_r = Eigen::Vector3d(0.0, 0.0, 0.0);
    angular_velocity_r = Eigen::Vector3d(0.0, 0.0, 0.0);
    linear_acceleration_r = Eigen::Vector3d(0.0, 0.0, 0.0);
    angular_acceleration_r = Eigen::Vector3d(0.0, 0.0, 0.0);;
  }
  // get state variables
  std::array<double, kDOF*6> jacobian_array = model_->zeroJacobian(franka::Frame::kEndEffector, robot_state);
  Eigen::Map<const Eigen::Matrix<double, 6, kDOF>> jacobian(jacobian_array.data());
  Eigen::Map<const Eigen::Matrix<double, kDOF, 1>> dq(robot_state.dq.data());
  Eigen::Matrix4d O_T_ee;
  frankaPoseArrayToEigenMatrix(robot_state.O_T_EE, O_T_ee);
  Eigen::Affine3d current_transform(O_T_ee);
  Eigen::Vector3d current_position(current_transform.translation());
  Eigen::Quaterniond current_orientation(current_transform.rotation());
  current_orientation.normalize();

  //Calculate the real twist of the current robot state
  Eigen::Vector3d real_v = jacobian.topLeftCorner(3, 7) * dq;
  Eigen::Vector3d real_w = jacobian.bottomLeftCorner(3, 7) * dq;
  real_v = real_v.unaryExpr([](double x) { return (abs(x) < 1e-4) ? 0. : x; });
  real_w = real_w.unaryExpr([](double x) { return (abs(x) < 1e-4) ? 0. : x; });
  // Obtain the real twist of the current robot state
  Eigen::VectorXd real_twist(6);
  real_twist.head(3) = real_v;
  real_twist.tail(3) = real_w;

  // energy tank regulation for the desired wrench
  // create temporary variables to strictly prevent read-write conflict
  double wrench_coefficient = 1.0;
  Eigen::Vector3d desired_force;
  Eigen::Vector3d desired_torque;
  if (energy_tank_interface_ != nullptr) {
    energy_tank_interface_->get_wrench_coefficient(wrench_coefficient);
  }
  if (*has_desired_wrench_to_follow_) {
    desired_force = wrench_coefficient * (*desired_force_);
    desired_torque = wrench_coefficient * (*desired_torque_);
  }
  else {
    desired_force.setZero();
    desired_torque.setZero();
  }


  if (*use_admittance_controller_ && admittance_controller_ != nullptr && !*pause_admittance_controller_) {
    if (!admittance_controller_->is_ready()) {
      // Obtain the reference twist from the cartesian motion planner
      Eigen::VectorXd reference_twist(6);
      reference_twist.head(3) = linear_velocity_r;
      reference_twist.tail(3) = angular_velocity_r;

      admittance_controller_->setStartState(
        position_r,
        orientation_r,
        current_position,
        current_orientation,
        real_twist,
        reference_twist
        );
    }

    // use the external_wrench_to_simulate to compute the desired wrench
    if(*use_external_wrench_to_simulate_ && *has_external_wrench_to_simulate_){
        const Eigen::Map<const Eigen::Matrix<double, 6, 1>> wrench(
                external_wrench_to_simulate_->data());

        Eigen::VectorXd min_sim_external_wrench = Eigen::VectorXd::Map(
                min_external_wrench_to_simulate.data(),
                min_external_wrench_to_simulate.size());
        Eigen::VectorXd max_sim_external_wrench = Eigen::VectorXd::Map(
                max_external_wrench_to_simulate.data(),
                max_external_wrench_to_simulate.size());
        const auto clamped_wrench =
                wrench.cwiseMax(min_sim_external_wrench).cwiseMin(max_sim_external_wrench);

        if (clamped_wrench != wrench) {
            RCLCPP_INFO_STREAM(logger_, "\n" << wrench.transpose());
            RCLCPP_INFO_STREAM(logger_, "\n" << clamped_wrench.transpose());
            RCLCPP_INFO_STREAM(logger_, "------------");
        }

        *desired_force_ = clamped_wrench.head(3);
        *desired_torque_ = clamped_wrench.tail(3);
        if(desired_force_->norm() > 5.0 || desired_torque_->norm() > 1.0){
            double magnify_factor = 3;
            std::array<double, 6> mag_ma;
            std::array<double, 6> mag_ba;
            std::array<double, 6> mag_ka;
            std::transform(ma_->begin(), ma_->end(), mag_ma.begin(),
                           [magnify_factor](double val) { return val * magnify_factor; });
            std::transform(ba_->begin(), ba_->end(), mag_ba.begin(),
                           [magnify_factor](double val) { return val * magnify_factor; });
            std::transform(ka_->begin(), ka_->end(), mag_ka.begin(),
                           [magnify_factor](double val) { return val * magnify_factor; });
            admittance_controller_->reset_parameter(mag_ma, mag_ba, mag_ka);
        }
        else{
            admittance_controller_->reset_parameter(*ma_, *ba_, *ka_);
        }
    }

    if (use_tracking_mode_) {
      admittance_controller_->update(
      desired_force,
      desired_torque,
      *external_force_,
      *external_torque_,
      position_r,
      orientation_r,
      linear_velocity_r,
      angular_velocity_r,
      linear_acceleration_r,
      angular_acceleration_r,
      *admittance_controller_output_);

      position_d = admittance_controller_output_->xa_pos;
      orientation_d = admittance_controller_output_->xa_quat;
      linear_velocity_d = admittance_controller_output_->xa_dot_pos;
      angular_velocity_d = admittance_controller_output_->xa_dot_rot;
      linear_acceleration_d = admittance_controller_output_->xa_ddot_pos;
      angular_acceleration_d = admittance_controller_output_->xa_ddot_rot;
    }
    else {
      admittance_controller_->update(
      desired_force,
      desired_torque,
      *external_force_,
      *external_torque_,
      position_r,
      orientation_r,
      *admittance_controller_output_);

      position_d = admittance_controller_output_->xa_pos;
      orientation_d = admittance_controller_output_->xa_quat;
    }
  }
  else {
    position_d = position_r;
    orientation_d = orientation_r;
    linear_velocity_d = linear_velocity_r;
    angular_velocity_d = angular_velocity_r;
    linear_acceleration_d = linear_acceleration_r;
    angular_acceleration_d = angular_acceleration_r;
  }

  //compute position error
  Eigen::Matrix<double, 6, 1> error;
  error.head(3) << current_position - position_d;
  //compute orientation error
  if (orientation_d.coeffs().dot(current_orientation.coeffs()) < 0.0) {
    current_orientation = Eigen::Quaterniond(-current_orientation.w(),
                                             -current_orientation.x(),
                                             -current_orientation.y(),
                                             -current_orientation.z());
  }
  Eigen::Quaternion error_quaternion(current_orientation.inverse() * orientation_d);
  // ----------- accurate process ----------
  // Eigen::Vector3d error_rotation;
  // double angle = 2.0 * std::atan2(error_quaternion.vec().norm(), error_quaternion.w());
  // if (error_quaternion.vec().norm() > 1e-6) {
  //   error_rotation = angle * error_quaternion.vec().normalized();
  // } else {
  //   error_rotation = 2.0 * error_quaternion.vec();  // 小角度近似
  // }
  // error.tail(3) = - current_transform.rotation() * error_rotation;

  // ---------- libfranka's process ----------
  error.tail(3) << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();
  error.tail(3) << - current_transform.rotation() * error.tail(3);

  double w = error_quaternion.w();
  if (w > 1.0) w = 1.0;
  if (w < -1.0) w = -1.0;
  double angle_rad = 2.0 * std::acos(std::abs(w));
  {
    std::lock_guard<std::mutex> lock(*mtx_);
    (*control_error_)[0] = error.head<3>().norm();
  }
  {
    std::lock_guard<std::mutex> lock(*mtx_);
    (*control_error_)[1] = angle_rad * 180.0 / M_PI;
  }

  calculateNullSpaceTorque();

  Eigen::MatrixXd lambda_pos(3, 3);
  Eigen::MatrixXd lambda_ori(3, 3);
  lambda_pos = *lambda_pos_;
  lambda_ori = *lambda_ori_;

  // compute tau_task
  if(use_mass_matrix_){
    error.head(3) = error.head(3).unaryExpr([](double x) { return (abs(x) < 1e-4) ? 0. : x; });
    error.tail(3) = error.tail(3).unaryExpr([](double x) { return (abs(x) < 5e-3) ? 0. : x; });
    error = -error;
      if (use_tracking_mode_) {
        Eigen::VectorXd twist_error(6);
        twist_error.head(3) = real_twist.head(3) - linear_velocity_d;
        twist_error.tail(3) = real_twist.tail(3) - angular_velocity_d;
        twist_error = twist_error_mean_filter_->update(twist_error);
        twist_error = twist_error_low_pass_filter_->update(twist_error);
        Eigen::Matrix<double, 3, 3> damp_c_pos = lambda_pos * damping->topLeftCorner(3, 3);
        Eigen::Matrix<double, 3, 3> damp_c_rot = lambda_ori * damping->bottomRightCorner(3, 3);
        tau_task << jacobian.topLeftCorner(3, 7).transpose() *
            (lambda_pos *
            (stiffness->topLeftCorner(3, 3) * error.head(3) + linear_acceleration_d)
            - damp_c_pos * twist_error.head(3)) +
          jacobian.bottomLeftCorner(3, 7).transpose() *
            (lambda_ori *
            (stiffness->bottomRightCorner(3, 3) * error.tail(3) + angular_acceleration_d)
            - damp_c_rot * twist_error.tail(3));

        // Energy tank state variable update
        if (energy_tank_interface_ != nullptr && reliability_ != nullptr && *has_reliability_received_) {
          Eigen::Matrix<double, 6, 1> x_d_dot = {
            linear_velocity_d[0], linear_velocity_d[1], linear_velocity_d[2],
            angular_velocity_d[0], angular_velocity_d[1], angular_velocity_d[2]
          };
          Eigen::Matrix<double, 6, 1> F_d = {
            -(desired_force)[0], -(desired_force)[1], -(desired_force)[2],
            -(desired_torque)[0], -(desired_torque)[1], -(desired_torque)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dp_dot = {
            linear_velocity_r[0], linear_velocity_r[1], linear_velocity_r[2],
            angular_velocity_r[0], angular_velocity_r[1], angular_velocity_r[2],
          };
          Eigen::Matrix<double, 6, 1> F_ext = {
            (*external_force_)[0], (*external_force_)[1], (*external_force_)[2],
            (*external_torque_)[0], (*external_torque_)[1], (*external_torque_)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dot_cartesian_error = twist_error.matrix();
          AdmittanceState admittance_state;
          admittance_controller_ ->getstate(admittance_state);
          Eigen::Matrix<double, 6, 1> x_dot_admittance_error = {
            admittance_state.xa_dot_pos[0], admittance_state.xa_dot_pos[1], admittance_state.xa_dot_pos[2],
            admittance_state.xa_dot_rot[0], admittance_state.xa_dot_rot[1], admittance_state.xa_dot_rot[2]
          };
          Eigen::Matrix<double, 6, 6> damp_a = admittance_controller_->get_damping_matrix();
          energy_tank_interface_->update_state_variables(
            x_d_dot,
            F_d,
            x_dp_dot,
            F_ext,
            x_dot_cartesian_error,
            x_dot_admittance_error,
            damp_c_pos,
            damp_c_rot,
            damp_a,
            *reliability_
            );
        }
      }
      else {
        Eigen::Matrix<double, 3, 3> damp_c_pos = lambda_pos * damping->topLeftCorner(3, 3);
        Eigen::Matrix<double, 3, 3> damp_c_rot = lambda_ori * damping->bottomRightCorner(3, 3);
        tau_task << jacobian.topLeftCorner(3, 7).transpose() *
                    (lambda_pos *
                    (stiffness->topLeftCorner(3, 3) * error.head(3)) -
                    damp_c_pos * real_v) +
                  jacobian.bottomLeftCorner(3, 7).transpose() *
                    (lambda_ori *
                    (stiffness->bottomRightCorner(3, 3) * error.tail(3)) -
                    damp_c_rot * real_w);

        // Energy tank state variable update
        if (energy_tank_interface_ != nullptr && reliability_ != nullptr && *has_reliability_received_) {
          Eigen::Matrix<double, 6, 1> x_d_dot = {
            linear_velocity_d[0], linear_velocity_d[1], linear_velocity_d[2],
            angular_velocity_d[0], angular_velocity_d[1], angular_velocity_d[2]
          };
          Eigen::Matrix<double, 6, 1> F_d = {
            -(desired_force)[0], -(desired_force)[1], -(desired_force)[2],
            -(desired_torque)[0], -(desired_torque)[1], -(desired_torque)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dp_dot = {
            linear_velocity_r[0], linear_velocity_r[1], linear_velocity_r[2],
            angular_velocity_r[0], angular_velocity_r[1], angular_velocity_r[2],
          };
          Eigen::Matrix<double, 6, 1> F_ext = {
            (*external_force_)[0], (*external_force_)[1], (*external_force_)[2],
            (*external_torque_)[0], (*external_torque_)[1], (*external_torque_)[2]
          };
          Eigen::VectorXd twist_error(6);
          twist_error.head(3) = real_v;
          twist_error.tail(3) = real_w;
          Eigen::Matrix<double, 6, 1> x_dot_cartesian_error = twist_error.matrix();
          AdmittanceState admittance_state;
          admittance_controller_ ->getstate(admittance_state);
          Eigen::Matrix<double, 6, 1> x_dot_admittance_error = {
            admittance_state.xa_dot_pos[0], admittance_state.xa_dot_pos[1], admittance_state.xa_dot_pos[2],
            admittance_state.xa_dot_rot[0], admittance_state.xa_dot_rot[1], admittance_state.xa_dot_rot[2]
          };
          Eigen::Matrix<double, 6, 6> damp_a = admittance_controller_->get_damping_matrix();
          energy_tank_interface_->update_state_variables(
            x_d_dot,
            F_d,
            x_dp_dot,
            F_ext,
            x_dot_cartesian_error,
            x_dot_admittance_error,
            damp_c_pos,
            damp_c_rot,
            damp_a,
            *reliability_
            );
        }
      }
    }
  else{
      if (use_tracking_mode_) {
        Eigen::VectorXd twist_error(6);
        twist_error.head(3) = real_twist.head(3) - linear_velocity_d;
        twist_error.tail(3) = real_twist.tail(3) - angular_velocity_d;
        twist_error = twist_error_mean_filter_->update(twist_error);
        twist_error = twist_error_low_pass_filter_->update(twist_error);
        tau_task << jacobian.transpose() * (-*stiffness * error - *damping * twist_error )
                  + jacobian.topLeftCorner(3, 7).transpose() * lambda_pos * linear_acceleration_d
                  + jacobian.bottomLeftCorner(3, 7).transpose() * lambda_ori * angular_acceleration_d;

        // ---------for estimating the energy tank initialized energy--------- //
        if (estimate_energy_tank_) {
            // cartesian dynamic energy
          double cartesian_dynamic_energy = 0.5 * (real_twist.head(3).transpose() * lambda_pos * real_twist.head(3) +
                               real_twist.tail(3).transpose() * lambda_ori * real_twist.tail(3)).value();
          {
            std::lock_guard<std::mutex> lock(*mtx_);
            (*energy_estimator_information)[0] = cartesian_dynamic_energy;
          }
          // cartesian elastic potential energy
          double cartesian_elastic_potential_energy = 0.5 * (error.transpose() * *stiffness * error).value();
          {
            std::lock_guard<std::mutex> lock(*mtx_);
            (*energy_estimator_information)[1] = cartesian_elastic_potential_energy;
          }

          if (*use_admittance_controller_ && admittance_controller_ &&
            !*pause_admittance_controller_ && admittance_controller_->is_ready()) {
            AdmittanceState admittance_state;
            admittance_controller_->getstate(admittance_state);
            // admittance dynamic energy
            Eigen::Matrix<double, 3, 3> M_a_pos =
              admittance_controller_->get_mass_matrix().topLeftCorner(3, 3);
            Eigen::Matrix<double, 3, 3> M_a_rot =
              admittance_controller_->get_mass_matrix().bottomRightCorner(3, 3);
            double admittance_dynamic_energy =
              0.5 * (admittance_state.xa_dot_pos.transpose() * M_a_pos * admittance_state.xa_dot_pos +
              admittance_state.xa_dot_rot.transpose() * M_a_rot * admittance_state.xa_dot_rot).value();
            {
              std::lock_guard<std::mutex> lock(*mtx_);
              (*energy_estimator_information)[2] = admittance_dynamic_energy;
            }
            // admittance elastic potential energy
            Eigen::Matrix<double, 3, 3> K_a_pos =
              admittance_controller_->get_stiffness_matrix().topLeftCorner(3, 3);
            Eigen::Matrix<double, 3, 3> K_a_rot =
              admittance_controller_->get_stiffness_matrix().bottomRightCorner(3, 3);
            double admittance_elastic_potential_energy =
              0.5 * (admittance_state.xa_pos.transpose() * K_a_pos * admittance_state.xa_pos +
                admittance_state.xa_rot.transpose() * K_a_rot * admittance_state.xa_rot).value();
            {
              std::lock_guard<std::mutex> lock(*mtx_);
              (*energy_estimator_information)[3] = admittance_elastic_potential_energy;
            }
            if (cartesian_dynamic_energy < 0.0) RCLCPP_ERROR(logger_, "Cartesian dynamic energy is less than 0.0!");
            if (cartesian_elastic_potential_energy < 0.0)
              RCLCPP_ERROR(logger_, "Cartesian elastic potential energy is less than 0.0!");
            if (admittance_dynamic_energy < 0.0) RCLCPP_ERROR(logger_, "Admittance dynamic energy is less than 0.0!");
            if (admittance_elastic_potential_energy < 0.0)
              RCLCPP_ERROR(logger_, "Admittance elastic potential energy is less than 0.0!");
            assert(cartesian_dynamic_energy >= 0.0 && cartesian_elastic_potential_energy >= 0.0 &&
              admittance_dynamic_energy >= 0.0 && admittance_elastic_potential_energy >= 0.0);
          }
          else RCLCPP_WARN_ONCE(logger_, "Admittance controller is not activated."
                                         " Admittance estimate energy cannot be obtained!");
        }
        // update energy tank state variables
        if (energy_tank_interface_ != nullptr && reliability_ != nullptr && *has_reliability_received_) {
          Eigen::Matrix<double, 6, 1> x_d_dot = {
            linear_velocity_d[0], linear_velocity_d[1], linear_velocity_d[2],
            angular_velocity_d[0], angular_velocity_d[1], angular_velocity_d[2]
          };
          Eigen::Matrix<double, 6, 1> F_d = {
            -(desired_force)[0], -(desired_force)[1], -(desired_force)[2],
            -(desired_torque)[0], -(desired_torque)[1], -(desired_torque)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dp_dot = {
            linear_velocity_r[0], linear_velocity_r[1], linear_velocity_r[2],
            angular_velocity_r[0], angular_velocity_r[1], angular_velocity_r[2],
          };
          Eigen::Matrix<double, 6, 1> F_ext = {
            (*external_force_)[0], (*external_force_)[1], (*external_force_)[2],
            (*external_torque_)[0], (*external_torque_)[1], (*external_torque_)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dot_cartesian_error = twist_error.matrix();
          AdmittanceState admittance_state;
          admittance_controller_ ->getstate(admittance_state);
          Eigen::Matrix<double, 6, 1> x_dot_admittance_error = {
            admittance_state.xa_dot_pos[0], admittance_state.xa_dot_pos[1], admittance_state.xa_dot_pos[2],
            admittance_state.xa_dot_rot[0], admittance_state.xa_dot_rot[1], admittance_state.xa_dot_rot[2]
          };
          Eigen::Matrix<double, 6, 6> damp_a = admittance_controller_->get_damping_matrix();
          energy_tank_interface_->update_state_variables(
            x_d_dot,
            F_d,
            x_dp_dot,
            F_ext,
            x_dot_cartesian_error,
            x_dot_admittance_error,
            *damping,
            damp_a,
            *reliability_
            );
        }
      }
      else {
        tau_task << jacobian.transpose() * (-*stiffness * error - *damping * real_twist);

        // ---------for estimating the energy tank initialized energy--------- //
        if (estimate_energy_tank_) {
            // cartesian dynamic energy
          double cartesian_dynamic_energy = 0.5 * (real_twist.head(3).transpose() * lambda_pos * real_twist.head(3) +
                               real_twist.tail(3).transpose() * lambda_ori * real_twist.tail(3)).value();
          {
            std::lock_guard<std::mutex> lock(*mtx_);
            (*energy_estimator_information)[0] = cartesian_dynamic_energy;
          }
          // cartesian elastic potential energy
          double cartesian_elastic_potential_energy = 0.5 * (error.transpose() * *stiffness * error).value();
          {
            std::lock_guard<std::mutex> lock(*mtx_);
            (*energy_estimator_information)[1] = cartesian_elastic_potential_energy;
          }

          if (*use_admittance_controller_ && admittance_controller_ &&
            !*pause_admittance_controller_ && admittance_controller_->is_ready()) {
            AdmittanceState admittance_state;
            admittance_controller_->getstate(admittance_state);
            // admittance dynamic energy
            Eigen::Matrix<double, 3, 3> M_a_pos =
              admittance_controller_->get_mass_matrix().topLeftCorner(3, 3);
            Eigen::Matrix<double, 3, 3> M_a_rot =
              admittance_controller_->get_mass_matrix().bottomRightCorner(3, 3);
            double admittance_dynamic_energy =
              0.5 * (admittance_state.xa_dot_pos.transpose() * M_a_pos * admittance_state.xa_dot_pos +
              admittance_state.xa_dot_rot.transpose() * M_a_rot * admittance_state.xa_dot_rot).value();
            {
              std::lock_guard<std::mutex> lock(*mtx_);
              (*energy_estimator_information)[2] = admittance_dynamic_energy;
            }
            // admittance elastic potential energy
            Eigen::Matrix<double, 3, 3> K_a_pos =
              admittance_controller_->get_stiffness_matrix().topLeftCorner(3, 3);
            Eigen::Matrix<double, 3, 3> K_a_rot =
              admittance_controller_->get_stiffness_matrix().bottomRightCorner(3, 3);
            double admittance_elastic_potential_energy =
              0.5 * (admittance_state.xa_pos.transpose() * K_a_pos * admittance_state.xa_pos +
                admittance_state.xa_rot.transpose() * K_a_rot * admittance_state.xa_rot).value();
            {
              std::lock_guard<std::mutex> lock(*mtx_);
              (*energy_estimator_information)[3] = admittance_elastic_potential_energy;
            }
            if (cartesian_dynamic_energy < 0.0) RCLCPP_ERROR(logger_, "Cartesian dynamic energy is less than 0.0!");
            if (cartesian_elastic_potential_energy < 0.0)
              RCLCPP_ERROR(logger_, "Cartesian elastic potential energy is less than 0.0!");
            if (admittance_dynamic_energy < 0.0) RCLCPP_ERROR(logger_, "Admittance dynamic energy is less than 0.0!");
            if (admittance_elastic_potential_energy < 0.0)
              RCLCPP_ERROR(logger_, "Admittance elastic potential energy is less than 0.0!");
            assert(cartesian_dynamic_energy >= 0.0 && cartesian_elastic_potential_energy >= 0.0 &&
              admittance_dynamic_energy >= 0.0 && admittance_elastic_potential_energy >= 0.0);
          }
          else RCLCPP_WARN_ONCE(logger_, "Admittance controller is not activated."
                                         " Admittance estimate energy cannot be obtained!");
        }
        // Energy tank state variable update
        if (energy_tank_interface_ != nullptr && reliability_ != nullptr && *has_reliability_received_) {
          // NOTE: use real x_dot instead of x_d_dot
          Eigen::Matrix<double, 6, 1> x_d_dot = {
            real_twist[0], real_twist[1], real_twist[2],
            real_twist[3], real_twist[4], real_twist[5]
          };
          Eigen::Matrix<double, 6, 1> F_d = {
            -(desired_force)[0], -(desired_force)[1], -(desired_force)[2],
            -(desired_torque)[0], -(desired_torque)[1], -(desired_torque)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dp_dot = {
            linear_velocity_r[0], linear_velocity_r[1], linear_velocity_r[2],
            angular_velocity_r[0], angular_velocity_r[1], angular_velocity_r[2],
          };
          Eigen::Matrix<double, 6, 1> F_ext = {
            (*external_force_)[0], (*external_force_)[1], (*external_force_)[2],
            (*external_torque_)[0], (*external_torque_)[1], (*external_torque_)[2]
          };
          Eigen::Matrix<double, 6, 1> x_dot_cartesian_error = real_twist.matrix();
          AdmittanceState admittance_state;
          admittance_controller_ ->getstate(admittance_state);
          Eigen::Matrix<double, 6, 1> x_dot_admittance_error = {
            admittance_state.xa_dot_pos[0], admittance_state.xa_dot_pos[1], admittance_state.xa_dot_pos[2],
            admittance_state.xa_dot_rot[0], admittance_state.xa_dot_rot[1], admittance_state.xa_dot_rot[2]
          };
          Eigen::Matrix<double, 6, 6> damp_a = admittance_controller_->get_damping_matrix();
          energy_tank_interface_->update_state_variables(
            x_d_dot,
            F_d,
            x_dp_dot,
            F_ext,
            x_dot_cartesian_error,
            x_dot_admittance_error,
            *damping,
            damp_a,
            *reliability_
            );
        }
      }
  }

  {
    std::lock_guard<std::mutex> lock(*mtx_);
    *tau_task_ = tau_task;
  }

  std::array<double, kDOF> coriolis_array = model_->coriolis(robot_state);
  Eigen::Array<double, kDOF, 1> coriolis(coriolis_array.data());
  Eigen::Matrix<double, kDOF, kDOF> null_space_m;

  null_space_m = *nullSpace;

  // compute tau_fence
  std::array<double, kDOF> alpha;
  for (int i = 0; i < kDOF; ++i) {
    double distance_to_max_q = kMaxQ[i] - robot_state.q[i];
    double distance_to_min_q = robot_state.q[i] - kMinQ[i];
    if (distance_to_max_q < kFenceMargin && distance_to_max_q > 0.5 * kFenceMargin) {
      tau_fence[i] = -kFenceWeight[i] * (1 / distance_to_max_q - 1 / kFenceMargin);
    }
    if (distance_to_min_q < kFenceMargin && distance_to_min_q > 0.5 * kFenceMargin) {
      tau_fence[i] = kFenceWeight[i] * (1 / distance_to_min_q - 1 / kFenceMargin);
    }
    double qi_qfence = std::min(distance_to_max_q / kFenceMargin, distance_to_min_q / kFenceMargin);
    alpha[i] = std::min(2 * qi_qfence, 1.);
    alpha[i] = std::max(0., alpha[i]);
  }

  {
    std::lock_guard<std::mutex> lock(*mtx_);
    nsp_torque = *cmd_null_space_torque;
  }

  // Manipulation optimization
  if (use_nsp_manipulation_optimization_) {
    tau_d << tau_task + nsp_torque;
  }
  else {
    tau_d << tau_task;
  }
  // Static position optimization
  if (use_nsp_static_position_optimization_){
      Eigen::VectorXd current_q = Eigen::VectorXd::Map(robot_state.q.data(), robot_state.q.size());
      tau_d = tau_d + null_space_m * 5.0 * (*home_position_ - current_q);
  }

  for (int i = 0; i < kDOF; ++i) {
    if (alpha[i] >= 0 && alpha[i] < 1) {
      tau_d[i] = alpha[i] * tau_d[i];
      cartesian_motion_planner_->reset();
      if (*use_admittance_controller_ && admittance_controller_) {
        admittance_controller_->reset();
      }
      RCLCPP_WARN(logger_, "The joint %d has nearly reached its limit.", i+1);
    }
  }
   tau_d = tau_d + coriolis.matrix() + null_space_m * tau_fence;
  std::array<double, kDOF> tau_cmd_array{};
  std::copy(tau_d.cbegin(), tau_d.cend(), tau_cmd_array.data());
  *joint_torques_cmd_ = smoothEffortCommands(tau_cmd_array);
}

void CartesianImpedanceNSPControlGenerator::calculateNullSpaceTorque() const{
  franka::RobotState robot_state = *current_state_;
  double epsilon = 1e-3;
  std::array<double, kDOF> q = robot_state.q;
  std::array<double, 42> jacobian_array = model_->zeroJacobian(franka::Frame::kEndEffector, robot_state);
  Eigen::Map<const Eigen::Matrix<double, 6, kDOF>> J0(jacobian_array.data());
  std::vector<Eigen::Matrix<double, 6, kDOF>> dJ_dqi(kDOF);

  for (size_t i = 0; i < kDOF; ++i) {
    std::array<double, kDOF> q_eps = q;
    q_eps[i] += epsilon;
    std::array<double, 42> jacobian_eps_array = model_->zeroJacobian(franka::Frame::kEndEffector, q_eps,
      robot_state.F_T_EE, robot_state.EE_T_K);
    Eigen::Map<const Eigen::Matrix<double, 6, 7>> J_eps(jacobian_eps_array.data());
    dJ_dqi[i] = (J_eps - J0) / epsilon;
  }

  Eigen::Matrix<double, kDOF, 1> dJJT;
  for (size_t i = 0; i < kDOF; ++i) {
    Eigen::Matrix<double, 6, kDOF>& dJ = dJ_dqi[i];
    Eigen::Matrix<double, 6, 6> sum = dJ * J0.transpose() + J0 * dJ.transpose();
    dJJT[i] = sum.diagonal().sum();
  }

  Eigen::Matrix<double, kDOF, 1> dJJT_max, dq_max, dq_JJ;
  dJJT_max.fill(2.0);
  dq_max.fill(1.0);

  for (size_t i = 0; i < kDOF; ++i) {
    if (dJJT[i] > dJJT_max[i]) dq_JJ[i] = dq_max[i];
    else if (dJJT[i] < -dJJT_max[i]) dq_JJ[i] = -dq_max[i];
    else dq_JJ[i] = dq_max[i]*(dJJT[i]/dJJT_max[i]);
  }

  Eigen::Matrix<double, kDOF, 1> torque_JJ, torque_JJ_null, Knsp;
  Knsp << 10, 10, 10, 10, 10, 10, 10;
  torque_JJ = Knsp.cwiseProduct(dq_JJ);

  //Nullspace
  Eigen::Matrix<double, 7, 7> M;
  if(nsp_type_ == "dynamically_consistent"){
    std::array<double, 49> mass_array = model_->mass(robot_state);
    M = Eigen::Map<Eigen::Matrix<double, 7, 7>>(mass_array.data());
    M = M + Eigen::Matrix<double, 7, 7>(residual_mass->asDiagonal());
  }
  else if(nsp_type_ == "kinematic"){
    M = Eigen::MatrixXd::Identity(7, 7);
  }
  else {
    RCLCPP_WARN(logger_, "Wrong null space matrix type, using default kinematic null space matrix!");
    M = Eigen::MatrixXd::Identity(7, 7);
  }

  Eigen::Matrix<double, 7, 7> M_inv = M.inverse();
  Eigen::MatrixXd Lambda_inv(6, 6);
  Lambda_inv << J0 * M_inv * J0.transpose();
  Eigen::MatrixXd Lambda(6, 6);
  PInverse(Lambda_inv, Lambda);

  Eigen::MatrixXd lambda_pos_inv(3,3);
  lambda_pos_inv = Lambda_inv.block(0, 0, 3, 3);
  Eigen::MatrixXd lambda_ori_inv(3,3);
  lambda_ori_inv = Lambda_inv.block(3, 3, 3, 3);
  Eigen::MatrixXd Lambda_pos(3, 3);
  Eigen::MatrixXd Lambda_ori(3, 3);
  PInverse(lambda_pos_inv, Lambda_pos);
  PInverse(lambda_ori_inv, Lambda_ori);
  *lambda_pos_ = Lambda_pos;
  *lambda_ori_ = Lambda_ori;

  Eigen::Matrix<double, kDOF, 6> J_inv;
  J_inv << M_inv * J0.transpose() * Lambda;
  Eigen::Matrix<double, kDOF, kDOF> Nullspace;
  Nullspace = Eigen::MatrixXd::Identity(kDOF, kDOF) - J_inv * J0;
  *nullSpace = Nullspace;

  torque_JJ_null = Nullspace * torque_JJ;
  Eigen::VectorXd torque_max_null(kDOF), torque_acceleration_max_null(kDOF), torque_limited_null(kDOF);
  double scale = 1;
  double scale_tmp = 1;
  torque_max_null << 4, 4, 4, 4, 2.5, 2, 2;
  torque_acceleration_max_null << 500, 500, 500, 500, 500, 500, 500;
  torque_limited_null.fill(0.0);

  for (size_t i = 0; i < kDOF; ++i) {
    if (torque_JJ_null[i] > torque_max_null[i]) {
      scale_tmp = torque_max_null[i]/torque_JJ_null[i];
      if (scale_tmp<scale) scale = scale_tmp;
    }
    else if (torque_JJ_null[i] < -torque_max_null[i]) {
      scale_tmp = -torque_max_null[i]/torque_JJ_null[i];
      if (scale_tmp<scale) scale = scale_tmp;
    }
  }
  if (scale <= 1 && scale >=0) {
    torque_limited_null = torque_JJ_null * scale;
  }


  for (size_t i = 0; i < kDOF; ++i) {
    if ((torque_limited_null[i] - (*prev_null_space_torque)[i]) > torque_acceleration_max_null[i] / *freq_) {
      torque_limited_null[i] = (*prev_null_space_torque)[i] + torque_acceleration_max_null[i] / *freq_;
    }
    else if ((torque_limited_null[i] - (*prev_null_space_torque)[i]) < -torque_acceleration_max_null[i] / *freq_) {
      torque_limited_null[i] = (*prev_null_space_torque)[i] - torque_acceleration_max_null[i] / *freq_;
    }
  }

  {
    std::lock_guard<std::mutex> lock(*mtx_);
    *cmd_null_space_torque = torque_limited_null;
  }

  *prev_null_space_torque = torque_limited_null;
}


bool CartesianImpedanceNSPControlGenerator::control() {
  try {
      robot_->control([this](const franka::RobotState &robot_state,
                             const franka::Duration &period) -> franka::Torques {
          return this->controlCallback(robot_state, period);
      });
  } catch (const franka::Exception &e) {
    if (std::string(e.what()) != "shutdown") {
      RCLCPP_WARN(logger_, "Franka exception thrown: %s", e.what());
      RCLCPP_WARN(logger_, "Current joint positions:");
      logArrayLike(logger_, current_state_->q);
      RCLCPP_WARN(logger_, "Joint torque commands:");
      logArrayLike(logger_, *joint_torques_cmd_);
      try {
        robot_->automaticErrorRecovery();
        *has_start_state_ = false;
        *elapsed_time_ = 0.0;
        cartesian_motion_planner_->reset();
        if (*use_admittance_controller_ && admittance_controller_) {
          admittance_controller_->reset();
        }
        return true;
      } catch (const franka::Exception &e_final) {
        RCLCPP_ERROR(logger_,
                     "Exception thrown during automatic error recovery %s",
                     e_final.what());
      }
    }
  }
  return false;
}

void CartesianImpedanceNSPControlGenerator::setTargetTransformationMatrix(
      const Eigen::Matrix4d &target_matrix,
      const double &expected_time) {
  if (!*has_start_state_ || !cartesian_motion_planner_->isReady()) {
    RCLCPP_WARN(
        logger_,
        "The target transformation matrix cannot be set without defined start states.");
    return;
  }

  if (!(*has_target_transformation_matrix_to_regulate)) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 3) {
      RCLCPP_DEBUG(logger_, "Do not set external wrench within the first 3 "
                            "seconds of program start.");
      return;
        }
    RCLCPP_INFO_ONCE(logger_, "Target transformation matrix activated");
  }
  {
    std::lock_guard<std::mutex> lock(*mtx_);
    *target_transformation_matrix_to_regulate_ = target_matrix;
    *has_target_transformation_matrix_to_regulate = true;
  }
  if (expected_time < 1e-6) {
    RCLCPP_WARN(
        logger_,
        "Expected time must be greater than zero.");
    return;
  }
  //calculate the expected linear and angular velocity
  double v_target;
  double angle;
  Eigen::Affine3d target_m(target_matrix);
  Eigen::Matrix4d current_transform;
  frankaPoseArrayToEigenMatrix(current_state_->O_T_EE, current_transform);
  Eigen::Affine3d current_m(current_transform);
  Eigen::Vector3d position_error(target_m.translation() - current_m.translation());
  if (position_error.norm() < 1e-6) {
    v_target = 0;
  }
  else {
    v_target = position_error.norm() / expected_time;
  }
  Eigen::Quaterniond target_Q(target_m.rotation());
  Eigen::Quaterniond current_Q(current_m.rotation());
  target_Q.normalize();
  current_Q.normalize();
  if (target_Q.coeffs().dot(current_Q.coeffs()) < 0) {
    target_Q = Eigen::Quaterniond(-target_Q.w(), -target_Q.x(), -target_Q.y(), -target_Q.z());
  }

  Eigen::Quaterniond q_diff = target_Q * current_Q.conjugate();
  Eigen::Vector3d axis = {q_diff.x(), q_diff.y(), q_diff.z()};
  if (axis.norm() < 1e-6) {
    angle = 0.0;
  }
  else {
    double cos_theta = std::clamp(q_diff.w(), -1.0, 1.0);
    angle = 2 * std::acos(cos_theta);
  }
  double w_target = angle / expected_time;
  if (!cartesian_motion_planner_->setGoalState(*target_transformation_matrix_to_regulate_, v_target, w_target)) {
    RCLCPP_WARN(logger_, "Failed to set goal state.");
  }
}

void CartesianImpedanceNSPControlGenerator::setTargetTransformationMatrix(
      const Eigen::Matrix4d &target_matrix) {
  if (!*has_start_state_ || !cartesian_motion_planner_->isReady()) {
    RCLCPP_WARN(
        logger_,
        "The target transformation matrix cannot be set without defined start states.");
    return;
  }

  if (!(*has_target_transformation_matrix_to_regulate)) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 3) {
      RCLCPP_DEBUG(logger_, "Do not set target transformation matrix within the first 3 "
                            "seconds of program start.");
      return;
        }
    RCLCPP_INFO_ONCE(logger_, "Target transformation matrix activated");
  }
  {
    std::lock_guard<std::mutex> lock(*mtx_);
    *target_transformation_matrix_to_regulate_ = target_matrix;
    *has_target_transformation_matrix_to_regulate = true;
  }
  if (!cartesian_motion_planner_->setGoalState(*target_transformation_matrix_to_regulate_, 0.08, 0.2)) {
    RCLCPP_WARN(logger_, "Failed to set goal state.");
  }
}

void CartesianImpedanceNSPControlGenerator::getControlError(minder1_msgs::msg::ControlError &control_error)
  const{
    {
      std::lock_guard<std::mutex> lock(*mtx_);
      control_error.position_error = (*control_error_)[0];
      control_error.angle_error = (*control_error_)[1];
    }
}

bool CartesianImpedanceNSPControlGenerator::getEnergyEstimator
  (minder1_msgs::msg::EnergyEstimator &energy_estimator_msg) const {
  if (estimate_energy_tank_) {
    {
      std::lock_guard<std::mutex> lock(*mtx_);
      energy_estimator_msg.cartesian_dynamic_energy = (*energy_estimator_information)[0];
      energy_estimator_msg.cartesian_elastic_potential_energy = (*energy_estimator_information)[1];
      if (*use_admittance_controller_ && admittance_controller_ &&
            !*pause_admittance_controller_ && admittance_controller_->is_ready()) {
        energy_estimator_msg.admittance_dynamic_energy = (*energy_estimator_information)[2];
        energy_estimator_msg.admittance_elastic_potential_energy = (*energy_estimator_information)[3];
            }
    }
    return true;
  }
  return false;
}

void CartesianImpedanceNSPControlGenerator::getNspTorque(sensor_msgs::msg::JointState &nsp_msg) const {
  Eigen::VectorXd nsp_torque(7);
  {
    std::lock_guard<std::mutex> lock(*mtx_);
    nsp_torque = *cmd_null_space_torque;
  }
  nsp_msg.effort.assign(nsp_torque.data(), nsp_torque.data() + 7);
  nsp_msg.position.assign(tau_task_->data(), tau_task_->data() + 7);
}

void CartesianImpedanceNSPControlGenerator::setStartState(const franka::RobotState &robot_state) const {
  // Initialize the initial cartesian pose
  frankaPoseArrayToEigenMatrix(robot_state.O_T_EE, *initial_pose_matrix_);
  // Initialize the motion planner in cartesian space and admittance controller
  cartesian_motion_planner_->setStartState(robot_state);
  // reset speed factor
  *speed_factor_ = 1.0;
  if (!cartesian_motion_planner_->getOutput(*cartesian_motion_output_)) {
    RCLCPP_WARN(logger_, "Get cartesian motion output failed.");
    return;
  }
  // reset the desired, external and simulated wrench
  if (*has_desired_wrench_to_follow_) {
    desired_force_->setZero();
    desired_torque_->setZero();
    *has_desired_wrench_to_follow_ = false;
  }
  if (*has_external_wrench_) {
    external_force_->setZero();
    external_torque_->setZero();
    *has_external_wrench_ = false;
  }
  if (*has_external_wrench_to_simulate_) {
    *external_wrench_to_simulate_ = std::array<double, 6>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    *has_external_wrench_to_simulate_ = false;
  }
  *has_start_state_ = true;
}

void CartesianImpedanceNSPControlGenerator::setDesiredWrench(
  const Eigen::Vector3d &desired_force,
  const Eigen::Vector3d &desired_torque) const {
  if(*use_external_wrench_to_simulate_){
      RCLCPP_INFO_ONCE(
              logger_,
              "Desired wrench set failed, because using the external_wrench_to_simulate as the desired wrench instead.");
      return;
  }
  if (!*use_admittance_controller_ || !admittance_controller_) {
    RCLCPP_WARN_ONCE(
    logger_,
    "Desired wrench set failed, because not using admittance controller or the admittance controller is nullptr.");
    return;
  }
  if (!*has_start_state_ || !admittance_controller_->is_ready()) {
    RCLCPP_WARN_ONCE(
        logger_,
        "The desired wrench cannot be set without defined start states.");
    return;
  }
  if (!(*has_desired_wrench_to_follow_)) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 5) {
      RCLCPP_DEBUG(logger_, "Do not set desired wrench within the first 5 "
                            "seconds of program start.");
      return;
        }
    RCLCPP_INFO_ONCE(logger_, "Desired wrench activated");
  }
  *desired_force_ = desired_force;
  *desired_torque_ = desired_torque;
  *has_desired_wrench_to_follow_ = true;
}

void CartesianImpedanceNSPControlGenerator::setExternalWrench(
  const Eigen::Vector3d &external_force,
  const Eigen::Vector3d &external_torque) const {
  if (!*use_admittance_controller_ || !admittance_controller_) {
    RCLCPP_WARN_ONCE(
    logger_,
    "External wrench set failed, because not using admittance controller or the admittance controller is nullptr.");
    return;
  }
  if (!*has_start_state_ || !admittance_controller_->is_ready()) {
    RCLCPP_WARN_ONCE(
        logger_,
        "The external wrench cannot be set without defined start states.");
    return;
  }
  if (!(*has_external_wrench_)) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 5) {
      RCLCPP_DEBUG(logger_, "Do not set external wrench within the first 5 "
                            "seconds of program start.");
      return;
        }
    RCLCPP_INFO_ONCE(logger_, "External wrench activated");
  }
  *external_force_ = external_force;
  *external_torque_ = external_torque;
  *has_external_wrench_ = true;
}

void CartesianImpedanceNSPControlGenerator::setExternalWrenchToSimulate(
        const std::array<double, 6> &wrench_array) const{
    if(!*use_external_wrench_to_simulate_){
        RCLCPP_INFO_ONCE(logger_, "The external wrench to simulated can not be set due to the param"
                                  "use_external_wrench_to_simulate_ is false");
        return;
    }
    if (!*has_start_state_) {
        RCLCPP_WARN_ONCE(
                logger_,
                "The external wrench cannot be set without defined start states.");
        return;
    }

    if (!*has_external_wrench_to_simulate_) {
        const auto current_time = std::chrono::steady_clock::now();
        if (const auto elapsed_time =
                    std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                                     *start_time_);
                elapsed_time.count() < 10) {
            RCLCPP_DEBUG(logger_, "Do not set external simulated wrench within the first 10 "
                                  "seconds of program start.");
            return;
        }
        RCLCPP_INFO_ONCE(logger_, "External wrench simulation activated");
    }

    *external_wrench_to_simulate_ = wrench_array;
    *has_external_wrench_to_simulate_ = true;
}

void CartesianImpedanceNSPControlGenerator::setReliability(double const &reliability) const {
  if (reliability_ != nullptr) {
    {
      std::lock_guard<std::mutex> lock(*mtx_);
      *reliability_ = reliability;
      if (!(*has_reliability_received_)) {
        *has_reliability_received_ = true;
      }
    }
  }
  else RCLCPP_WARN_ONCE(logger_, "The reliability cannot be set because it is a nullptr.");
}
///////////////////////////////////////////////////////////////////////////////

LeaderArmControlGenerator::LeaderArmControlGenerator(
    const std::shared_ptr<franka::Robot> &robot,
    const std::shared_ptr<franka::Model> &model, const rclcpp::Logger &logger,
    const std::vector<double> &discount_factors,
    const Eigen::VectorXd &home_position,
    const Eigen::Matrix4d &home_transform_matrix)
    : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix) {
  // TODO create a server to set k_gains, d_gains and make this to be false.
  is_zero_force_control_ = std::make_shared<bool>(true);

  k_gains_ = std::make_shared<Eigen::Array<double, kDOF, 1>>();
  *k_gains_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  d_gains_ = std::make_shared<Eigen::Array<double, kDOF, 1>>();
  *d_gains_ = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

  RCLCPP_INFO_STREAM(logger_, "K gains set as: " << k_gains_->transpose());
  RCLCPP_INFO_STREAM(logger_, "D gains set as: " << d_gains_->transpose());

  max_external_wrench_ = std::make_shared<Eigen::Matrix<double, 6, 1>>();
  *max_external_wrench_ << 30, 30, 30, 10, 10, 10;

  has_external_wrench_to_simulate_ = std::make_shared<bool>(false);
  external_wrench_to_simulate_ = std::make_shared<std::array<double, 6>>();

  nullSpace = std::make_shared<Eigen::Matrix<double, kDOF, kDOF>>();
  prev_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  cmd_null_space_torque = std::make_shared<Eigen::VectorXd>(kDOF);
  *prev_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  *cmd_null_space_torque << 0, 0, 0, 0, 0, 0, 0;
  start_time_ = std::make_shared<std::chrono::steady_clock::time_point>(
      std::chrono::steady_clock::now());
}

franka::Torques LeaderArmControlGenerator::controlCallback(
    const franka::RobotState &robot_state,
    const franka::Duration &period) const {
  if (!rclcpp::ok()) {
    throw franka::ControlException("shutdown");
  }

  *current_state_ = robot_state;
  *elapsed_time_ += period.toSec();

  if (!*has_start_state_) {
    setStartState(*current_state_);
  }

  if (!*is_zero_force_control_) {
    updateMotion(period);
  }

  updateControl(robot_state);
  return *joint_torques_cmd_;
}

void LeaderArmControlGenerator::updateControl(
    const franka::RobotState &robot_state) const {
  Eigen::VectorXd tau_task(kDOF), tau_friction(kDOF), tau_sim_external(kDOF);
  Eigen::VectorXd tau_fence(kDOF);
  Eigen::VectorXd tau_cmd(kDOF);
  Eigen::VectorXd ft_drive(6);
  Eigen::VectorXd tau_compensation(kDOF);

  if (*is_zero_force_control_) {
    tau_task.setZero();
  } else {
    const Eigen::Array<double, kDOF, 1> q(robot_state.q.data());
    const Eigen::Array<double, kDOF, 1> dq(robot_state.dq.data());
    const Eigen::Array<double, kDOF, 1> q_d(joint_positions_cmd_->data());
    tau_task << *k_gains_ * (q_d - q) - *d_gains_ * dq;
  }

  if (*is_zero_force_control_ && *has_external_wrench_to_simulate_) {
    std::array<double, 42> J_array =
        model_->bodyJacobian(franka::Frame::kStiffness, robot_state);
    Eigen::Map<Eigen::Matrix<double, 6, 7>> J_matrix(J_array.data());
    Eigen::Matrix<double, 7, 6> JT = J_matrix.transpose();

    ft_drive.setZero();
    for (int i = 0; i < 6; i++) {
      if (std::abs(robot_state.O_F_ext_hat_K.at(i)) > 1 && i <3) {
        ft_drive[i] = -robot_state.O_F_ext_hat_K.at(i) * 0.4;
      }
      else if (std::abs(robot_state.O_F_ext_hat_K.at(i)) > 0.05 && i == 3) {
        ft_drive[i] = -robot_state.O_F_ext_hat_K.at(i) * 1;
      }
      else if (std::abs(robot_state.O_F_ext_hat_K.at(i)) > 0.05 && i == 4) {
        ft_drive[i] = -robot_state.O_F_ext_hat_K.at(i) * 1;
      }
      else if (std::abs(robot_state.O_F_ext_hat_K.at(i)) > 0.05 && i == 5) {
        ft_drive[i] = -robot_state.O_F_ext_hat_K.at(i) * 0.0;
      }
      else ft_drive[i] = 0.0;
    }
    tau_compensation.setZero();
    std::array<double, 42> J_array_O =
    model_->zeroJacobian(franka::Frame::kStiffness, robot_state);
    Eigen::Map<Eigen::Matrix<double, 6, 7>> J_matrix_O(J_array_O.data());
    tau_compensation = J_matrix_O.transpose() * ft_drive;


    const Eigen::Map<const Eigen::Matrix<double, 6, 1>> wrench(
        external_wrench_to_simulate_->data());

    const auto clamped_wrench =
        wrench.cwiseMax(-*max_external_wrench_).cwiseMin(*max_external_wrench_);

    if (clamped_wrench != wrench) {
      RCLCPP_INFO_STREAM(logger_, "\n" << wrench.transpose());
      RCLCPP_INFO_STREAM(logger_, "\n" << clamped_wrench.transpose());
      RCLCPP_INFO_STREAM(logger_, "------------");
    }

    tau_sim_external = 0.8 * JT * wrench;
  } else {
    tau_sim_external.setZero();
  }

  tau_fence.setZero();
  std::array<double, kDOF> alpha;
  for (int i = 0; i < kDOF; ++i) {
    double distance_to_max_q = kMaxQ[i] - robot_state.q[i];
    double distance_to_min_q = robot_state.q[i] - kMinQ[i];
    if (distance_to_max_q < kFenceMargin && distance_to_max_q > 0.5 * kFenceMargin) {
      tau_fence[i] = -kFenceWeight[i] * (1 / distance_to_max_q - 1 / kFenceMargin);
    }
    if (distance_to_min_q < kFenceMargin && distance_to_min_q > 0.5 * kFenceMargin) {
      tau_fence[i] = kFenceWeight[i] * (1 / distance_to_min_q - 1 / kFenceMargin);
    }
    double qi_qfence = std::min(distance_to_max_q / kFenceMargin, distance_to_min_q / kFenceMargin);
    alpha[i] = std::min(2 * qi_qfence - 1, 1.);
    alpha[i] = std::max(0., alpha[i]);
  }
  for (int i = 0; i < kDOF; ++i) {
    if (alpha[i] >= 0 && alpha[i] < 1) {
      tau_compensation[i] = alpha[i] * tau_compensation[i];
      RCLCPP_WARN(logger_, "The joint %d has nearly reached its limit.", i+1);
    }
  }

  std::array<double, kDOF> coriolis_array = model_->coriolis(robot_state);
  Eigen::Array<double, kDOF, 1> coriolis(coriolis_array.data());

  tau_cmd << tau_task + tau_sim_external + *cmd_null_space_torque +
                 coriolis.matrix();
  std::array<double, kDOF> tau_cmd_array{};

  std::copy(tau_cmd.cbegin(), tau_cmd.cend(), tau_cmd_array.begin());
  *joint_torques_cmd_ = smoothEffortCommands(tau_cmd_array);
}

bool LeaderArmControlGenerator::control() {
  try {
    robot_->control([this](const franka::RobotState &robot_state,
                           const franka::Duration &period) -> franka::Torques {
      return this->controlCallback(robot_state, period);
    });
  } catch (const franka::Exception &e) {
    if (std::string(e.what()) != "shutdown") {
      RCLCPP_WARN(logger_, "Franka exception thrown: %s", e.what());
      RCLCPP_WARN(logger_, "Current joint positions:");
      logArrayLike(logger_, current_state_->q);
      RCLCPP_WARN(logger_, "Joint torque commands:");
      logArrayLike(logger_, *joint_torques_cmd_);
      try {
        robot_->automaticErrorRecovery();
        *has_start_state_ = false;
        return true;
      } catch (const franka::Exception &e_final) {
        RCLCPP_ERROR(logger_,
                     "Exception thrown during automatic error recovery %s",
                     e_final.what());
      }
    }
  }
  return false;
}

void LeaderArmControlGenerator::setExternalWrenchToSimulate(
    const std::array<double, 6> &wrench_array) {
  if (!*has_start_state_) {
    RCLCPP_WARN(
        logger_,
        "The external wrench cannot be set without defined start states.");
    return;
  }

  if (!*has_external_wrench_to_simulate_) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 10) {
      RCLCPP_DEBUG(logger_, "Do not set external wrench within the first 10 "
                            "seconds of program start.");
      return;
    }
    RCLCPP_INFO_ONCE(logger_, "External wrench simulation activated");
  }

  *external_wrench_to_simulate_ = wrench_array;
  *has_external_wrench_to_simulate_ = true;
}

void LeaderArmControlGenerator::calculateNullSpaceTorque() const{
  franka::RobotState robot_state = *current_state_;
  double epsilon = 1e-3;
  std::array<double, kDOF> q = robot_state.q;
  std::array<double, 42> jacobian_array = model_->zeroJacobian(franka::Frame::kStiffness, robot_state);
  Eigen::Map<const Eigen::Matrix<double, 6, kDOF>> J0(jacobian_array.data());
  std::vector<Eigen::Matrix<double, 6, kDOF>> dJ_dqi(kDOF);

  for (size_t i = 0; i < kDOF; ++i) {
    std::array<double, kDOF> q_eps = q;
    q_eps[i] += epsilon;
    std::array<double, 42> jacobian_eps_array = model_->zeroJacobian(franka::Frame::kStiffness, q_eps,
      robot_state.F_T_EE, robot_state.EE_T_K);
    Eigen::Map<const Eigen::Matrix<double, 6, 7>> J_eps(jacobian_eps_array.data());
    dJ_dqi[i] = (J_eps - J0) / epsilon;
  }

  Eigen::Matrix<double, kDOF, 1> dJJT;
  for (size_t i = 0; i < kDOF; ++i) {
    Eigen::Matrix<double, 6, kDOF>& dJ = dJ_dqi[i];
    Eigen::Matrix<double, 6, 6> sum = dJ * J0.transpose() + J0 * dJ.transpose();
    dJJT[i] = sum.diagonal().sum();
  }

  Eigen::Matrix<double, kDOF, 1> dJJT_max, dq_max, dq_JJ;
  dJJT_max.fill(2.0);
  dq_max.fill(4.8);

  for (size_t i = 0; i < kDOF; ++i) {
    if (dJJT[i] > dJJT_max[i]) dq_JJ[i] = dq_max[i];
    else if (dJJT[i] < -dJJT_max[i]) dq_JJ[i] = -dq_max[i];
    else dq_JJ[i] = dq_max[i]*(dJJT[i]/dJJT_max[i]);
  }

  Eigen::Matrix<double, kDOF, 1> torque_JJ, torque_JJ_null, Knsp;
  Knsp << 35, 30, 35, 25, 20, 20, 18;
  torque_JJ = Knsp.cwiseProduct(dq_JJ);

  //Nullspace
  Eigen::Matrix<double, 7, 7> M;
  M = Eigen::MatrixXd::Identity(7, 7);
  Eigen::Matrix<double, 7, 7> M_inv = M.inverse();
  Eigen::MatrixXd Lambda_inv(6, 6);
  Lambda_inv << J0 * M_inv * J0.transpose();
  Eigen::MatrixXd Lambda(6, 6);
  PInverse(Lambda_inv, Lambda);

  Eigen::Matrix<double, kDOF, 6> J_inv;
  J_inv << M_inv * J0.transpose() * Lambda;
  Eigen::Matrix<double, kDOF, kDOF> Nullspace;
  // Nullspace = Eigen::MatrixXd::Identity(kDOF, kDOF) - J0.transpose() * J_inv.transpose();
  Nullspace = Eigen::MatrixXd::Identity(kDOF, kDOF) - J_inv * J0;
  *nullSpace = Nullspace;

  torque_JJ_null = Nullspace * torque_JJ;
  Eigen::VectorXd torque_max_null(kDOF), torque_acceleration_max_null(kDOF), torque_limited_null(kDOF);
  double scale = 1;
  double scale_tmp = 1;
  torque_max_null << 4, 4, 4, 4, 2.5, 2, 2;
  torque_acceleration_max_null << 500, 500, 500, 500, 500, 500, 500;
  torque_limited_null.fill(0.0);

  for (size_t i = 0; i < kDOF; ++i) {
    if (torque_JJ_null[i] > torque_max_null[i]) {
      scale_tmp = torque_max_null[i]/torque_JJ_null[i];
      if (scale_tmp<scale) scale = scale_tmp;
    }
    else if (torque_JJ_null[i] < -torque_max_null[i]) {
      scale_tmp = -torque_max_null[i]/torque_JJ_null[i];
      if (scale_tmp<scale) scale = scale_tmp;
    }
  }
  if (scale <= 1 && scale >=0) {
    torque_limited_null = torque_JJ_null * scale;
  }


  for (size_t i = 0; i < kDOF; ++i) {
    if ((torque_limited_null[i] - (*prev_null_space_torque)[i]) > torque_acceleration_max_null[i] / *freq_) {
      torque_limited_null[i] = (*prev_null_space_torque)[i] + torque_acceleration_max_null[i] / *freq_;
    }
    else if ((torque_limited_null[i] - (*prev_null_space_torque)[i]) < -torque_acceleration_max_null[i] / *freq_) {
      torque_limited_null[i] = (*prev_null_space_torque)[i] - torque_acceleration_max_null[i] / *freq_;
    }
  }

  *cmd_null_space_torque = torque_limited_null;

  *prev_null_space_torque = torque_limited_null;
}


///////////////////////////////////////////////////////////////////////////////

ImpedanceControlGenerator::ImpedanceControlGenerator(
    const std::shared_ptr<franka::Robot> &robot,
    const std::shared_ptr<franka::Model> &model,
    const std::shared_ptr<Franka> &arm,
    const rclcpp::Logger &logger,
    const std::vector<double> &discount_factors,
    const Eigen::VectorXd &home_position,
    const Eigen::Matrix4d &home_transform_matrix)
    : JointBaseGenerator(robot, model, logger, discount_factors, home_position, home_transform_matrix), arm_(arm) {

  max_external_wrench_ = std::make_shared<Eigen::Matrix<double, 6, 1>>();
  *max_external_wrench_ << 30, 30, 30, 10, 10, 10;

  has_external_wrench_to_simulate_ = std::make_shared<bool>(false);
  external_wrench_to_simulate_ = std::make_shared<std::array<double, 6>>();

  start_time_ = std::make_shared<std::chrono::steady_clock::time_point>(
      std::chrono::steady_clock::now());

  start_read_loop();
  usleep(10000);

  if (!*has_start_state_) {
    state_locker.lock();
    setStartState(*current_state_);
    state_locker.unlock();
  }
}

franka::Torques ImpedanceControlGenerator::controlCallback(
    const franka::RobotState &robot_state,
    const franka::Duration &period) {

  if (!rclcpp::ok()) {
    throw franka::ControlException("shutdown");
  }

  state_locker.lock();
  *current_state_ = robot_state;
  state_locker.unlock();
  *elapsed_time_ += period.toSec();

  if (!*has_start_state_) {
    setStartState(*current_state_);
  }

  if (arm_->stopFlag) {
    this->stop();
  }

  std::array<double, 7> coriolis_array = model_->coriolis(robot_state);

  // 假设 arm_->joint->command->force 是 Eigen::Matrix<double, 7, 1> 或类似类型
  for (size_t i = 0; i < kDOF; ++i) {
    (*joint_torques_cmd_)[i] = arm_->joint->commond->force[i] + coriolis_array[i];
  }

  return *joint_torques_cmd_;
}

void ImpedanceControlGenerator::setExternalWrenchToSimulate(
    const std::array<double, 6> &wrench_array) {
  if (!*has_start_state_) {
    RCLCPP_WARN(
        logger_,
        "The external wrench cannot be set without defined start states.");
    return;
  }

  if (!*has_external_wrench_to_simulate_) {
    const auto current_time = std::chrono::steady_clock::now();
    if (const auto elapsed_time =
            std::chrono::duration_cast<std::chrono::seconds>(current_time -
                                                             *start_time_);
        elapsed_time.count() < 10) {
      RCLCPP_DEBUG(logger_, "Do not set external wrench within the first 10 "
                            "seconds of program start.");
      return;
        }
    RCLCPP_INFO_ONCE(logger_, "External wrench simulation activated");
  }

  *external_wrench_to_simulate_ = wrench_array;
  *has_external_wrench_to_simulate_ = true;
}

bool ImpedanceControlGenerator::control() {
  try {

    std::cout << " Franka torque control start. " << std::endl;
    robot_->control([this](const franka::RobotState& robot_state, franka::Duration period) -> franka::Torques {
      if (!is_controlling_) {
        robot_->stop();
      throw franka::ControlException("Control loop stopped is_controlling_ = false.");
    }
      // std::cout << "  interval " << (std::chrono::high_resolution_clock::now() - last_time).count() / 1000000.0 << std::endl;
      // last_time = std::chrono::high_resolution_clock::now();
      return this->controlCallback(robot_state, period);
    }, true, 500.0);

  } catch (const franka::Exception &e) {

    is_controlling_ = false;
    is_reading_ = false;
    robot_->stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    std::cout <<"Control loop stopped." <<std::endl;

    if (std::string(e.what()) != "shutdown") {
      RCLCPP_WARN(logger_, "Franka exception thrown: %s", e.what());
      RCLCPP_WARN(logger_, "Current joint positions:");
      state_locker.lock();
      logArrayLike(logger_, current_state_->q);
      state_locker.unlock();
      RCLCPP_WARN(logger_, "Joint torque commands:");
      logArrayLike(logger_, *joint_torques_cmd_);
      try {
        robot_->automaticErrorRecovery();
        *has_start_state_ = false;
        return true;
      } catch (const franka::Exception &e_final) {
        RCLCPP_ERROR(logger_,
                     "Exception thrown during automatic error recovery %s",
                     e_final.what());
      }
    }
  }
  return false;
}

void ImpedanceControlGenerator::start_read_loop()
{
  is_reading_ = true;
  std::thread t1(&ImpedanceControlGenerator::read_loop, this);
  t1.detach();
  //  t1.join();
}

void ImpedanceControlGenerator::start_control_loop()
{
  if(is_reading_) {
    is_reading_ = false;
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(1, 5);
    int num = dis(gen);
    std::this_thread::sleep_for(std::chrono::milliseconds(num));
  }
  is_controlling_ = true;
  std::thread t1(&ImpedanceControlGenerator::ctrl_loop, this);
  t1.detach();
  //  t1.join();
}

void ImpedanceControlGenerator::read_loop() {
  while (rclcpp::ok()  && is_reading_) {
    franka::RobotState robot_state_temp = robot_->readOnce();
    state_locker.lock();
    *current_state_ = robot_state_temp;
    state_locker.unlock();
  }
}

void ImpedanceControlGenerator::ctrl_loop() {
  control();
}

void ImpedanceControlGenerator::stop() {
  is_controlling_ = false;
  is_reading_ = false;
  // robot_->stop();
  // std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

bool ImpedanceControlGenerator::getCurrentState(franka::RobotState &state) {
  if (!*has_start_state_) {
    return false;
  }

  state_locker.lock();
  state = *current_state_;
  state_locker.unlock();
  return true;
}

///////////////////////////////////////////////////////////////////////////////

} // namespace minder1_franka_interface