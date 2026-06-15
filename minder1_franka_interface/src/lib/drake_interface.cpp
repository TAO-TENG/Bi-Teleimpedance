// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/logging.hpp>
#include <utility>

#include "minder1_franka_interface/drake_interface.hpp"
#include "minder1_franka_interface/utils.hpp"

namespace minder1_franka_interface {

DrakeInterface::DrakeInterface(const rclcpp::Logger &logger,
                               const std::string &robot_description,
                               const std::vector<double> &discount_factors,
                               const std::vector<std::string> &joint_names)
    : plant_(kDefaultStep), parser_(&plant_), logger_(logger) {
  for (const double discount_factor : discount_factors) {
    joint_velocity_discount_factors_.push_back(0.9 * discount_factor);
  }
  RCLCPP_INFO(logger_, "🎲 Drake interface's discount factor set as:");
  logArrayLike(logger_, joint_velocity_discount_factors_);

  if (robot_description.empty()) {
    throw std::runtime_error("Robot description is not set.");
  }
  robot_description_ = robot_description;

  // Drake initialization
  model_indexes_ = parser_.AddModelsFromString(robot_description_, "URDF");
  initializeDrakeActuators();
  plant_.Finalize();

  if (!joint_names.empty()) {
    for (const auto &name : joint_names) {
      const auto &joint = plant_.GetJointByName(name, model_indexes_[0]);
      const int joint_index = joint.position_start();
      joint_indexes_.push_back(joint_index);
      joint_names_.push_back(name);
    }
    RCLCPP_INFO(logger_, "Drake interface is enabled for joints:");
    logArrayLike(logger_, joint_names_);
    RCLCPP_INFO(logger_, "There indexes in drake:");
    logArrayLike(logger_, joint_indexes_);
  } else {
    RCLCPP_INFO(logger_, "Drake interface is enabled for all joints");
  }

  upper_position_limits_ = plant_.GetPositionUpperLimits();
  lower_position_limits_ = plant_.GetPositionLowerLimits();
}

void DrakeInterface::weldFloatingBase(const std::string &base_link) {
  const auto &base_body = plant_.GetBodyByName(base_link, model_indexes_[0]);
  plant_.WeldFrames(plant_.world_frame(), base_body.body_frame());
}

void DrakeInterface::initializeDrakeActuators() {
  urdf::Model model;
  if (!model.initString(robot_description_)) {
    RCLCPP_ERROR(logger_, "❌ Failed to initialize URDF model from string");
    throw std::runtime_error("URDF model not initialized");
  }

  for (drake::multibody::JointIndex joint_index(0);
       joint_index < plant_.num_joints(); ++joint_index) {
    const auto &joint = plant_.get_joint(joint_index);

    if (const auto *revolute_joint =
            dynamic_cast<const drake::multibody::RevoluteJoint<double> *>(
                &joint)) {
      plant_.AddJointActuator(revolute_joint->name() + "_actuator",
                              *revolute_joint,
                              model.getJoint(joint.name())->limits->effort);
    }
  }
}

bool DrakeInterface::solveIK(const Pose &ros_pose,
                             const JointState &current_state,
                             const std::string &base_name,
                             const std::string &ee_name,
                             JointState &target_state) const {
  drake::math::RigidTransformd drake_target_pose;
  geometryMsgPoseToDrakePose(ros_pose, drake_target_pose);

  Eigen::VectorXd initial_q;
  jointStateMsgToDrakePosition(current_state, initial_q);

  const auto context = plant_.CreateDefaultContext();
  plant_.SetPositions(context.get(), initial_q);

  drake::multibody::InverseKinematics ik(plant_);
  const auto &bf = plant_.GetFrameByName(base_name);
  const auto &eef = plant_.GetFrameByName(ee_name);

  const Eigen::Vector3d pos_slack = Eigen::Vector3d::Constant(0.01);
  ik.AddPositionConstraint(eef, Eigen::Vector3d::Zero(), bf,
                           drake_target_pose.translation() - pos_slack,
                           drake_target_pose.translation() + pos_slack);

  constexpr double angle_tolerance = 0.1;
  ik.AddOrientationConstraint(eef, drake::math::RotationMatrix<double>(), bf,
                              drake_target_pose.rotation(), angle_tolerance);

  const auto q_size = initial_q.size();
  ik.get_mutable_prog()->AddQuadraticErrorCost(
      Eigen::MatrixXd::Identity(q_size, q_size), initial_q, ik.q());

  ik.get_mutable_prog()->AddLinearCost(5e3 * pos_slack.sum());
  ik.get_mutable_prog()->AddLinearCost(5e3 * angle_tolerance);

  if (const auto result = Solve(ik.prog()); result.is_success()) {
    const Eigen::VectorXd solution = result.GetSolution(ik.q());
    const Eigen::VectorXd smoothed_solution = 0.5 * solution + 0.5 * initial_q;
    drakePositionToJointStateMsg(smoothed_solution, target_state);
    return true;
  }
  return false;
}

bool DrakeInterface::solveIK(const drake::math::RigidTransformd &drake_pose,
                             const Eigen::VectorXd &initial_q,
                             const std::string &base_name,
                             const std::string &ee_name,
                             Eigen::VectorXd &target_q) const {
  const auto context = plant_.CreateDefaultContext();
  plant_.SetPositions(context.get(), initial_q);

  drake::multibody::InverseKinematics ik(plant_);
  const auto &bf = plant_.GetFrameByName(base_name);
  const auto &eef = plant_.GetFrameByName(ee_name);

  const Eigen::Vector3d pos_slack = Eigen::Vector3d::Constant(0.01);
  ik.AddPositionConstraint(eef, Eigen::Vector3d::Zero(), bf,
                           drake_pose.translation() - pos_slack,
                           drake_pose.translation() + pos_slack);

  constexpr double angle_tolerance = 0.1;
  ik.AddOrientationConstraint(eef, drake::math::RotationMatrix<double>(), bf,
                              drake_pose.rotation(), angle_tolerance);

  const auto q_size = initial_q.size();
  ik.get_mutable_prog()->AddQuadraticErrorCost(
      Eigen::MatrixXd::Identity(q_size, q_size), initial_q, ik.q());

  ik.get_mutable_prog()->AddLinearCost(5e3 * pos_slack.sum());
  ik.get_mutable_prog()->AddLinearCost(5e3 * angle_tolerance);

  if (const auto result = Solve(ik.prog()); result.is_success()) {
    target_q = result.GetSolution(ik.q());
    return true;
  }
  return false;
}

void DrakeInterface::solveFK(const Eigen::VectorXd &q,
                             const std::string &base_name,
                             const std::string &ee_name,
                             RigidTransformd &drake_pose) const {
  const auto context = plant_.CreateDefaultContext();
  plant_.SetPositions(context.get(), q);

  const auto &base_frame = plant_.GetFrameByName(base_name);
  const auto &ee_frame = plant_.GetFrameByName(ee_name);
  drake_pose = plant_.CalcRelativeTransform(*context, base_frame, ee_frame);
  // std::cout << "Position: " << pose.translation().transpose() << "\n";
  // std::cout << "Rotation: \n" << pose.rotation().matrix() << "\n";
}

void DrakeInterface::generateDenseJointTrajectory(
    const JointTrajectory &sparse_joint_trajectory,
    JointTrajectory &dense_joint_trajectory, const bool &allow_optimization) {
  dense_joint_trajectory.header = sparse_joint_trajectory.header;
  dense_joint_trajectory.joint_names = sparse_joint_trajectory.joint_names;

  if (PiecewisePolynomial trajectory;
      jointTrajectoryToDrakeTrajectory(sparse_joint_trajectory, trajectory)) {
    drake::trajectories::PiecewisePolynomial<double> optimized_traj;
    if (allow_optimization &&
        optimizePiecewisePolynomialWithToppra(
            sparse_joint_trajectory.joint_names, trajectory, optimized_traj)) {
      trajectory = optimized_traj;
    }
    RCLCPP_INFO(logger_, "⏳ Trajectory execution time: %fs (segments: %i)",
                trajectory.end_time(), trajectory.get_number_of_segments());
    drakeTrajectoryToJointTrajectory(trajectory, dense_joint_trajectory);
  } else {
    dense_joint_trajectory = sparse_joint_trajectory;
  }
}

void DrakeInterface::generateDenseJointTrajectoryWithCartesian(
    const JointTrajectory &sparse_joint_trajectory,
    JointTrajectory &dense_joint_trajectory, const bool &allow_optimization) {
  dense_joint_trajectory.header = sparse_joint_trajectory.header;
  dense_joint_trajectory.joint_names = sparse_joint_trajectory.joint_names;

  std::string first_joint_name = dense_joint_trajectory.joint_names.at(0);
  std::string base_name;
  std::string ee_name;
  if (hasSubString(first_joint_name, "left")) {
    base_name = "left_arm_link0";
    ee_name = "left_arm_link8";
  } else if (hasSubString(first_joint_name, "right")) {
    base_name = "right_arm_link0";
    ee_name = "right_arm_link8";
  } else {
    throw std::runtime_error("Left or right should be in the joint name");
  }

  std::vector<double> times_from_start;
  std::vector<RigidTransformd> cartesian_knots;

  Eigen::VectorXd previous_q;
  bool previous_initialized = false;

  for (const auto &p : sparse_joint_trajectory.points) {
    double t = rclcpp::Duration(p.time_from_start).seconds();
    times_from_start.push_back(t);
    Eigen::VectorXd q;
    jointTrajectoryPointToDrakePosition(sparse_joint_trajectory.joint_names, p,
                                        q);

    if (!previous_initialized) {
      previous_q = q;
      previous_initialized = true;
    }

    RigidTransformd pose;
    solveFK(q, base_name, ee_name, pose);
    cartesian_knots.push_back(pose);
  }

  try {
    PiecewisePose cartesian_trajectory;
    createCartesianTrajectory(times_from_start, cartesian_knots,
                              cartesian_trajectory,
                              times_from_start.size() > 2);

    for (double t = cartesian_trajectory.start_time();
         t < cartesian_trajectory.end_time(); t += cartesian_traj_time_step_) {
      const auto pose = cartesian_trajectory.value(t);
      RigidTransformd drake_pose;
      eigenMatrixToDrakeRigidTransform(pose, drake_pose);

      Eigen::VectorXd q;
      if (!solveIK(drake_pose, previous_q, base_name, ee_name, q)) {
        RCLCPP_WARN(logger_, "IK failed at time %f, skipped", t);
        continue;
      }

      JointTrajectoryPoint wp;
      drakePositionToJointTrajectoryPoint(sparse_joint_trajectory.joint_names,
                                          q, t, wp);
      dense_joint_trajectory.points.push_back(wp);
    }

    JointTrajectoryPoint end_p = sparse_joint_trajectory.points.back();
    end_p.time_from_start =
        rclcpp::Duration::from_seconds(cartesian_trajectory.end_time());
    end_p.velocities.resize(end_p.positions.size(), 0.0);
    dense_joint_trajectory.points.push_back(end_p);

    if (allow_optimization) {
      PiecewisePolynomial trajectory;
      jointTrajectoryToDrakeTrajectory(dense_joint_trajectory, trajectory);

      if (PiecewisePolynomial optimized_traj;
          optimizePiecewisePolynomialWithToppra(
              dense_joint_trajectory.joint_names, trajectory, optimized_traj)) {
        drakeTrajectoryToJointTrajectory(optimized_traj,
                                         dense_joint_trajectory);
      }
    }
  } catch (const std::exception &e) {
    RCLCPP_ERROR(logger_, "Error in Cartesian trajectory generation: %s",
                 e.what());
    dense_joint_trajectory = sparse_joint_trajectory;
  }
}

void DrakeInterface::createCartesianTrajectory(
    const std::vector<double> &time_stamps,
    const std::vector<RigidTransformd> &cartesian_knots,
    PiecewisePose &cartesian_trajectory, const bool &cubic) {
  std::vector<Eigen::MatrixX<double>> translation_knots;
  std::vector<Quaterniond> rotation_knots;

  for (const auto &transform : cartesian_knots) {
    translation_knots.push_back(transform.translation());
    rotation_knots.push_back(transform.rotation().ToQuaternion());
  }

  PiecewisePolynomial translation_trajectory;
  if (cubic) {
    translation_trajectory = PiecewisePolynomial::CubicShapePreserving(
        time_stamps, translation_knots);
  } else {
    translation_trajectory =
        PiecewisePolynomial::FirstOrderHold(time_stamps, translation_knots);
  }

  std::unique_ptr<drake::trajectories::PiecewiseQuaternionSlerp<double>>
      rotation_trajectory = std::make_unique<
          drake::trajectories::PiecewiseQuaternionSlerp<double>>(
          time_stamps, rotation_knots);

  cartesian_trajectory = PiecewisePose(std::move(translation_trajectory),
                                       std::move(*rotation_trajectory));
}

bool DrakeInterface::optimizePiecewisePolynomialWithToppra(
    const std::vector<std::string> &names, const PiecewisePolynomial &traj,
    PiecewisePolynomial &traj_opt) {
  if (plant_.num_positions() != plant_.num_velocities()) {
    RCLCPP_ERROR(logger_, "⛔ TOPPRA does not support floating base robot.");
    return false;
  }

  Eigen::VectorXd lower_vel, upper_vel, lower_effort, upper_effort;
  getDiscountedVelocityConstraints(names, lower_vel, upper_vel, lower_effort,
                                   upper_effort);

  auto gp = drake::multibody::Toppra::CalcGridPoints(
      traj, drake::multibody::CalcGridPointsOptions());
  auto optimizer = drake::multibody::Toppra(traj, plant_, gp);

  optimizer.AddJointVelocityLimit(lower_vel, upper_vel);
  optimizer.AddJointTorqueLimit(lower_effort, upper_effort);

  auto result = optimizer.SolvePathParameterization();
  if (result.has_value()) {
    RCLCPP_INFO(logger_, "✔ Trajectory optimized with TOPPRA");
    // The result represents a time parameterization s(t), but not a trajectory
    // q(s)
    const auto &time_parameterization = result.value();
    const auto &parameterized_traj =
        drake::trajectories::PathParameterizedTrajectory<double>(
            traj, time_parameterization);

    std::vector<double> times = time_parameterization.get_segment_times();
    std::vector<Eigen::MatrixXd> samples;
    for (double t : times) {
      samples.push_back(parameterized_traj.value(t));
    }
    traj_opt = drake::trajectories::PiecewisePolynomial<
        double>::CubicWithContinuousSecondDerivatives(times, samples);
    return true;
  }
  RCLCPP_WARN(logger_, "❌ Failed to optimize trajectory with TOPPRA");
  return false;
}

void DrakeInterface::getDiscountedVelocityConstraints(
    const std::vector<std::string> &names, Eigen::VectorXd &lower_vel,
    Eigen::VectorXd &upper_vel, Eigen::VectorXd &lower_effort,
    Eigen::VectorXd &upper_effort) const {
  const auto upper_vel_limits = plant_.GetVelocityUpperLimits();
  const auto lower_vel_limits = plant_.GetVelocityLowerLimits();

  upper_vel = upper_vel_limits;
  lower_vel = lower_vel_limits;

  for (size_t i = 0; i < names.size(); ++i) {
    const auto &joint = plant_.GetJointByName(names[i], model_indexes_[0]);
    const int index = joint.position_start();
    upper_vel[index] =
        upper_vel_limits[index] * joint_velocity_discount_factors_[i];
    lower_vel[index] =
        lower_vel_limits[index] * joint_velocity_discount_factors_[i];
  }
  RCLCPP_WARN_STREAM(logger_, upper_vel);

  upper_effort = plant_.GetEffortUpperLimits() * effort_discount_factor_;
  lower_effort = plant_.GetEffortLowerLimits() * effort_discount_factor_;
}

void DrakeInterface::setJointVelocityDiscountFactors(
    const std::vector<double> &discount_factors) {
  for (size_t i = 0; i < discount_factors.size(); ++i) {
    joint_velocity_discount_factors_[i] = discount_factors[i] * 0.9;
  }
  RCLCPP_INFO(logger_, "🎲 Drake interface's discount factor updated as:");
  logArrayLike(logger_, joint_velocity_discount_factors_);
}

bool DrakeInterface::jointTrajectoryToDrakeTrajectory(
    const JointTrajectory &joint_trajectory,
    PiecewisePolynomial &drake_trajectory) {
  const auto joint_names = joint_trajectory.joint_names;

  std::vector<double> times_from_start;
  std::vector<Eigen::MatrixXd> knots;
  for (const auto &p : joint_trajectory.points) {
    times_from_start.push_back(rclcpp::Duration(p.time_from_start).seconds());
    Eigen::VectorXd q;
    jointTrajectoryPointToDrakePosition(joint_names, p, q);
    knots.emplace_back(q);
  }

  try {
    if (times_from_start.size() > 2) {
      drake_trajectory =
          PiecewisePolynomial::CubicShapePreserving(times_from_start, knots);
    } else {
      drake_trajectory =
          PiecewisePolynomial::FirstOrderHold(times_from_start, knots);
    }
    return true;
  } catch (const std::exception &e) {
    RCLCPP_ERROR(logger_, e.what());
    return false;
  }
}

void DrakeInterface::drakeTrajectoryToJointTrajectory(
    const PiecewisePolynomial &drake_trajectory,
    JointTrajectory &joint_trajectory) {
  for (double t = drake_trajectory.start_time();
       t < drake_trajectory.end_time(); t += joint_traj_time_step_) {
    Eigen::VectorXd q = drake_trajectory.value(t);

    JointTrajectoryPoint wp;
    drakePositionToJointTrajectoryPoint(joint_trajectory.joint_names, q, t, wp);
    joint_trajectory.points.push_back(wp);
  }

  // Make sure end reached
  JointTrajectoryPoint p_end;
  Eigen::VectorXd q_end = drake_trajectory.value(drake_trajectory.end_time());

  drakePositionToJointTrajectoryPoint(joint_trajectory.joint_names, q_end,
                                      drake_trajectory.end_time(), p_end);
  p_end.velocities.resize(p_end.positions.size()); // fill with 0
  joint_trajectory.points.push_back(p_end);
}

void DrakeInterface::jointTrajectoryPointToDrakePosition(
    const std::vector<std::string> &joint_names, const JointTrajectoryPoint &wp,
    Eigen::VectorXd &q) {
  q = plant_.GetPositions(*plant_.CreateDefaultContext(), model_indexes_[0]);
  for (size_t i = 0; i < joint_names.size(); ++i) {
    const auto &name = joint_names[i];
    const auto &joint = plant_.GetJointByName(name, model_indexes_[0]);
    const int joint_index = joint.position_start();
    q[joint_index] = wp.positions[i];
  }
}

void DrakeInterface::jointStateMsgToDrakePosition(const JointState &msg,
                                                  Eigen::VectorXd &q) const {
  q = plant_.GetPositions(*plant_.CreateDefaultContext(), model_indexes_[0]);
  if (joint_indexes_.empty()) {
    assert(msg.position.size() == plant_.num_positions());
    for (size_t i = 0; i < msg.position.size(); ++i) {
      q[i] = msg.position[i];
    }
  } else {
    for (size_t i = 0; i < joint_indexes_.size(); ++i) {
      q[joint_indexes_[i]] = msg.position[i];
    }
  }
}

void DrakeInterface::drakePositionToJointStateMsg(const Eigen::VectorXd &q,
                                                  JointState &msg) const {
  if (joint_indexes_.empty()) {
    for (size_t i = 0; i < q.size(); ++i) {
      msg.position[i] = q[i];
    }
  } else {
    for (size_t i = 0; i < joint_indexes_.size(); ++i) {
      msg.position.push_back(q[joint_indexes_[i]]);
      msg.name.push_back(joint_names_[i]);
    }
  }
}

void DrakeInterface::drakePositionToJointTrajectoryPoint(
    const std::vector<std::string> &names, const Eigen::VectorXd &q,
    const Eigen::VectorXd &dq, const double &time_from_start,
    JointTrajectoryPoint &wp) {
  for (const auto &joint_name : names) {
    const auto &joint = plant_.GetJointByName(joint_name, model_indexes_[0]);
    const int joint_index = joint.position_start();
    wp.positions.push_back(q[joint_index]);
    wp.velocities.push_back(dq[joint_index]);
  }
  wp.time_from_start = rclcpp::Duration::from_seconds(time_from_start);
}

void DrakeInterface::drakePositionToJointTrajectoryPoint(
    const std::vector<std::string> &names, const Eigen::VectorXd &q,
    const double &time_from_start, JointTrajectoryPoint &wp) {
  for (const auto &joint_name : names) {
    const auto &joint = plant_.GetJointByName(joint_name, model_indexes_[0]);
    const int joint_index = joint.position_start();
    wp.positions.push_back(q[joint_index]);
  }
  wp.time_from_start = rclcpp::Duration::from_seconds(time_from_start);
}

void DrakeInterface::geometryMsgPoseToDrakePose(
    const geometry_msgs::msg::Pose &pose_msg,
    drake::math::RigidTransformd &drake_pose) {
  const Eigen::Vector3d translation(pose_msg.position.x, pose_msg.position.y,
                                    pose_msg.position.z);

  const Eigen::Quaterniond rotation(
      pose_msg.orientation.w, pose_msg.orientation.x, pose_msg.orientation.y,
      pose_msg.orientation.z);

  drake_pose = drake::math::RigidTransformd(rotation, translation);
}

void DrakeInterface::eigenMatrixToDrakeRigidTransform(
    const Eigen::MatrixXd &pose_matrix, RigidTransformd &drake_pose) {
  if (pose_matrix.rows() != 4 || pose_matrix.cols() != 4) {
    throw std::runtime_error("Transformation matrix must be 4x4.");
  }

  Eigen::Matrix3d rotation_matrix = pose_matrix.block<3, 3>(0, 0);
  Eigen::Vector3d translation_vector = pose_matrix.block<3, 1>(0, 3);

  drake_pose =
      RigidTransformd(RotationMatrixd(rotation_matrix), translation_vector);
}

} // namespace minder1_franka_interface
