// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>

#include <urdf/model.h>

#ifdef WITH_DRAKE
#include <drake/common/find_resource.h>
#include <drake/common/text_logging.h>
#include <drake/common/trajectories/path_parameterized_trajectory.h>
#include <drake/common/trajectories/piecewise_polynomial.h>
#include <drake/common/trajectories/piecewise_pose.h>
#include <drake/math/rigid_transform.h>
#include <drake/multibody/inverse_kinematics/inverse_kinematics.h>
#include <drake/multibody/optimization/toppra.h>
#include <drake/multibody/parsing/parser.h>
#include <drake/multibody/plant/multibody_plant.h>
#include <drake/multibody/tree/multibody_tree.h>
#include <drake/multibody/tree/revolute_joint.h>
#include <drake/planning/trajectory_optimization/direct_collocation.h>
#include <drake/planning/trajectory_optimization/direct_transcription.h>
#include <drake/solvers/mathematical_program.h>
#include <drake/solvers/solve.h>
#endif

#include "minder1_franka_interface/utils.hpp"

namespace minder1_franka_interface {
constexpr double kDefaultStep = 0.001;

class DrakeInterface {
  using JointState = sensor_msgs::msg::JointState;
  using Pose = geometry_msgs::msg::Pose;
  using JointTrajectory = trajectory_msgs::msg::JointTrajectory;
  using JointTrajectoryPoint = trajectory_msgs::msg::JointTrajectoryPoint;
  using DisplayTrajectory = moveit_msgs::msg::DisplayTrajectory;
  using PiecewisePolynomial = drake::trajectories::PiecewisePolynomial<double>;
  using PiecewisePose = drake::trajectories::PiecewisePose<double>;
  using RigidTransformd = drake::math::RigidTransformd;
  using RotationMatrixd = drake::math::RotationMatrixd;
  using Quaterniond = Eigen::Quaterniond;

public:
  explicit DrakeInterface(const rclcpp::Logger &logger,
                          const std::string &robot_description,
                          const std::vector<double> &discount_factors,
                          const std::vector<std::string> &joint_names = {});
  ~DrakeInterface() = default;

  void
  generateDenseJointTrajectory(const JointTrajectory &sparse_joint_trajectory,
                               JointTrajectory &dense_joint_trajectory,
                               const bool &allow_optimization);

  void generateDenseJointTrajectoryWithCartesian(
      const JointTrajectory &sparse_joint_trajectory,
      JointTrajectory &dense_joint_trajectory, const bool &allow_optimization);

  void
  setJointVelocityDiscountFactors(const std::vector<double> &discount_factors);

  bool solveIK(const Pose &ros_pose, const JointState &current_state,
               const std::string &base_name, const std::string &ee_name,
               JointState &target_state) const;

  bool solveIK(const RigidTransformd &drake_pose,
               const Eigen::VectorXd &initial_q, const std::string &base_name,
               const std::string &ee_name, Eigen::VectorXd &target_q) const;

  void solveFK(const Eigen::VectorXd &q, const std::string &base_name,
               const std::string &ee_name, RigidTransformd &drake_pose) const;

private:
  // Drake objects
  drake::multibody::MultibodyPlant<double> plant_;
  drake::multibody::Parser parser_;
  std::vector<drake::multibody::ModelInstanceIndex> model_indexes_;

  std::vector<int> joint_indexes_;
  std::vector<std::string> joint_names_;

  Eigen::VectorXd upper_position_limits_;
  Eigen::VectorXd lower_position_limits_;

  std::string robot_description_;

  rclcpp::Logger logger_;

  // 0.05 is chosen through tests
  double joint_traj_time_step_{0.05};

  double cartesian_traj_time_step_{0.5};

  // 0.9 * ruckig velocity discount factor is reasonable
  std::vector<double> joint_velocity_discount_factors_;

  // If this value is too small, TOPPRA could fail. Reasonable are [0.5, 0.9]
  // Increase this will shorten the execution time
  double effort_discount_factor_{0.8};

  void initializeDrakeActuators();

  void weldFloatingBase(const std::string &base_link);

  static void createCartesianTrajectory(
      const std::vector<double> &time_stamps,
      const std::vector<RigidTransformd> &cartesian_knots,
      PiecewisePose &cartesian_trajectory, const bool& cubic);

  /**
   * Solves a Time Optimal Path Parameterization based on Reachability Analysis
   * (TOPPRA) to find the fastest traversal of a given path, satisfying the
   * given constraints.
   * @param names
   * @param traj
   * @param traj_opt
   * @return
   */
  bool
  optimizePiecewisePolynomialWithToppra(const std::vector<std::string> &names,
                                        const PiecewisePolynomial &traj,
                                        PiecewisePolynomial &traj_opt);

  /**
   * @brief Computes the discounted velocity and effort constraints based on the
   *        plant's velocity and effort limits.
   *
   * This function retrieves the upper and lower velocity limits and effort
   * limits from the associated plant and applies discount factors to calculate
   * the discounted constraints. The results are stored in the provided
   * reference parameters.
   *
   * @param[in] names
   *
   * @param[out] lower_vel    A reference to the vector that will hold the
   *                          discounted lower velocity limits.
   * @param[out] upper_vel    A reference to the vector that will hold the
   *                          discounted upper velocity limits.
   * @param[out] lower_effort A reference to the vector that will hold the
   *                          discounted lower effort limits.
   * @param[out] upper_effort A reference to the vector that will hold the
   *                          discounted upper effort limits.
   *
   * @note The discount factors for velocity and effort are defined by
   *       `velocity_discount_factor_` and `effort_discount_factor_`.
   */
  void getDiscountedVelocityConstraints(const std::vector<std::string> &names,
                                        Eigen::VectorXd &lower_vel,
                                        Eigen::VectorXd &upper_vel,
                                        Eigen::VectorXd &lower_effort,
                                        Eigen::VectorXd &upper_effort) const;

  /**
   * @brief Converts a joint trajectory point to Drake position vector.
   *
   * This function takes a list of joint names and a joint trajectory point,
   * and populates the position vector `q` with the corresponding positions
   * from the joint trajectory point. The positions are extracted based on
   * the indices of the joints in the plant model.
   *
   * @param[in] joint_names  A vector of strings representing the names of the
   *                         joints whose positions are to be updated.
   * @param[in] wp           A reference to a JointTrajectoryPoint containing
   *                         the desired joint positions.
   * @param[out] q           A reference to the Eigen vector that will be filled
   *                         with the updated positions corresponding to the
   *                         provided joint names.
   *
   * @note The positions in `q` are initialized to the current positions of the
   *       plant, and then updated with the values from the joint trajectory
   * point based on the joint names provided.
   */
  void jointTrajectoryPointToDrakePosition(
      const std::vector<std::string> &joint_names,
      const JointTrajectoryPoint &wp, Eigen::VectorXd &q);

  bool jointTrajectoryToDrakeTrajectory(const JointTrajectory &joint_trajectory,
                                        PiecewisePolynomial &drake_trajectory);

  void
  drakeTrajectoryToJointTrajectory(const PiecewisePolynomial &drake_trajectory,
                                   JointTrajectory &joint_trajectory);

  void jointStateMsgToDrakePosition(const JointState &msg,
                                    Eigen::VectorXd &q) const;

  void drakePositionToJointStateMsg(const Eigen::VectorXd &q,
                                    JointState &msg) const;

  void drakePositionToJointTrajectoryPoint(
      const std::vector<std::string> &names, const Eigen::VectorXd &q,
      const Eigen::VectorXd &dq, const double &time_from_start,
      JointTrajectoryPoint &wp);

  void drakePositionToJointTrajectoryPoint(
      const std::vector<std::string> &names, const Eigen::VectorXd &q,
      const double &time_from_start, JointTrajectoryPoint &wp);

  static void
  geometryMsgPoseToDrakePose(const geometry_msgs::msg::Pose &pose_msg,
                             drake::math::RigidTransformd &drake_pose);

  static void
  eigenMatrixToDrakeRigidTransform(const Eigen::MatrixXd &pose_matrix,
                                   RigidTransformd &drake_pose);
};
} // namespace minder1_franka_interface
