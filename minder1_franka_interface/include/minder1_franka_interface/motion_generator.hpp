// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <Eigen/Dense>
#include <rclcpp/logger.hpp>

#include <franka/control_types.h>
#include <franka/rate_limiting.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include <memory>

#include <swift/swift.hpp>

#include <minder1_franka_interface/utils.hpp>

#include <minder1_msgs/msg/control_error.hpp>
#include <minder1_msgs/msg/energy_estimator.hpp>

#include <thread>

#include <atomic>

#include <chrono>

#include <mutex>
#include <sensor_msgs/msg/detail/joint_state__struct.hpp>
#include "minder1_franka_interface/cartesian_motion_planner.hpp"
#include "minder1_franka_interface/admittance_controller.h"
#include "minder1_franka_interface/energy_tank.h"

#include "minder1_franka_interface/sri_interface.hpp"
#include <geometry_msgs/msg/vector3.h>
#include <franka_model/franka_bringup.h>

namespace minder1_franka_interface {

constexpr int kDOF = 7;
constexpr int mean_filter_window_size = 30;
constexpr double cutoff_freq = 100.0;

// https://frankaemika.github.io/docs/control_parameters.html#limits-for-franka-research-3
static constexpr std::array<double, 7> kMaxJointVelocity{
    {2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26}}; // [rad/s]
static constexpr std::array<double, 7> kMaxJointAcceleration{
    {10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0}}; // [rad/s²]
static constexpr std::array<double, 7> kMaxJointJerk{
    {5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0, 5000.0}}; // [rad/s^3]
static constexpr std::array<double, 7> kMaxTorque{
    {87, 87, 87, 87, 12, 12, 12}}; // Nm
static constexpr std::array<double, 7> kMaxQ{
    {2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159}};
static constexpr std::array<double, 7> kMinQ{
    {-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159}};
static constexpr std::array<double, 6> max_external_wrench_to_simulate{
    {30.0, 30.0, 30.0, 3.0, 3.0, 3.0}};
static constexpr std::array<double, 6> min_external_wrench_to_simulate{
    {-30.0, -30.0, -30.0, -3.0, -3.0, -3.0}};
//////////////////////////////////////////////////////////////////////////////
class JointBaseGenerator {
public:
  JointBaseGenerator() = delete;
  JointBaseGenerator(const std::shared_ptr<franka::Robot> &robot,
                     const std::shared_ptr<franka::Model> &model,
                     const rclcpp::Logger &logger,
                     const std::vector<double> &discount_factors,
                     const Eigen::VectorXd &home_position,
                     const Eigen::Matrix4d &home_transform_matrix);

  virtual ~JointBaseGenerator() = default;

  virtual bool control() = 0;

  bool getCurrentState(franka::RobotState &state) const;

  void setTargetState(const std::array<double, kDOF> &target_positions) const;

  void setTargetState(const std::array<double, kDOF> &target_positions,
                      const std::array<double, kDOF> &target_velocities) const;

  bool setJointDiscountFactors(
      const std::array<double, kDOF> &max_velocity_discounts,
      const std::array<double, kDOF> &max_acceleration_discounts,
      const std::array<double, kDOF> &max_jerk_discounts) const;

protected:
  std::shared_ptr<franka::Robot> robot_;
  std::shared_ptr<franka::Model> model_;
  rclcpp::Logger logger_;

  std::shared_ptr<std::vector<double>> discount_factors_;

  std::shared_ptr<franka::RobotState> current_state_;

  std::shared_ptr<double> elapsed_time_;

  std::shared_ptr<double> freq_;

  std::shared_ptr<bool> has_start_state_;

  std::shared_ptr<Eigen::Matrix4d> initial_pose_matrix_;

  std::unique_ptr<std::mutex> write_mutex_;

  std::shared_ptr<swift::Swift<kDOF>> joint_motion_generator_;
  std::shared_ptr<swift::InputParameter<kDOF>> input_param_;
  std::shared_ptr<swift::OutputParameter<kDOF>> output_param_;

  std::shared_ptr<std::array<double, kDOF>> joint_positions_cmd_;
  std::shared_ptr<std::array<double, kDOF>> joint_velocities_cmd_;
  std::shared_ptr<std::array<double, kDOF>> joint_torques_cmd_;

  std::shared_ptr<Eigen::VectorXd> home_position_;
  std::shared_ptr<Eigen::Matrix4d> home_transform_matrix_;

  std::array<double, kDOF>
  smoothPositionCommands(const std::array<double, kDOF> &positions) const;

  std::array<double, kDOF>
  smoothVelocityCommands(const std::array<double, kDOF> &velocities) const;

  std::array<double, kDOF>
  smoothEffortCommands(const std::array<double, kDOF> &efforts) const;

  virtual void setStartState(const franka::RobotState &robot_state) const;

  void updateMotion(const franka::Duration &period) const;

  std::shared_ptr<MeanFilter> twist_error_mean_filter_;
  std::shared_ptr<LowPassFilter> twist_error_low_pass_filter_;
};
//////////////////////////////////////////////////////////////////////////////
class JointPositionsMotionGenerator final : public JointBaseGenerator {

public:
  JointPositionsMotionGenerator() = delete;
  JointPositionsMotionGenerator(const std::shared_ptr<franka::Robot> &robot,
                                const std::shared_ptr<franka::Model> &model,
                                const rclcpp::Logger &logger,
                                const std::vector<double> &discount_factors,
                                const Eigen::VectorXd &home_position,
                                const Eigen::Matrix4d &home_transform_matrix);

  bool control() override;

protected:
  franka::JointPositions controlCallback(const franka::RobotState &robot_state,
                                         const franka::Duration &period) const;
};
//////////////////////////////////////////////////////////////////////////////
class JointVelocitiesMotionGenerator final : public JointBaseGenerator {
public:
  JointVelocitiesMotionGenerator() = delete;
  JointVelocitiesMotionGenerator(const std::shared_ptr<franka::Robot> &robot,
                                 const std::shared_ptr<franka::Model> &model,
                                 const rclcpp::Logger &logger,
                                 const std::vector<double> &discount_factors,
                                 const Eigen::VectorXd &home_position,
                                 const Eigen::Matrix4d &home_transform_matrix);

  bool control() override;

private:
  franka::JointVelocities controlCallback(const franka::RobotState &robot_state,
                                          const franka::Duration &period) const;
};
//////////////////////////////////////////////////////////////////////////////
class JointTorquesControlGenerator final : public JointBaseGenerator {
public:
  JointTorquesControlGenerator() = delete;
  JointTorquesControlGenerator(const std::shared_ptr<franka::Robot> &robot,
                               const std::shared_ptr<franka::Model> &model,
                               const rclcpp::Logger &logger,
                               const std::vector<double> &discount_factors,
                               const Eigen::VectorXd &home_position,
                               const Eigen::Matrix4d &home_transform_matrix);

  bool control() override;

  void setExternalWrenchToSimulate(const std::array<double, 6> &wrench_array);

protected:
  franka::Torques controlCallback(const franka::RobotState &robot_state,
                                  const franka::Duration &period) const;

  void updateControl(const franka::RobotState &robot_state) const;

private:
  static constexpr double kFenceMargin = 0.2;
  static constexpr std::array<double, kDOF> kFenceWeight{2, 2, 2, 2, 2, 1, 1};
  static constexpr std::array<double, kDOF> kFenceTorques{
      {1, 0, 0, 1, 0, 1, 1}};

  std::shared_ptr<std::chrono::steady_clock::time_point> start_time_;

  std::shared_ptr<bool> is_zero_force_control_;
  std::shared_ptr<Eigen::Array<double, kDOF, 1>> k_gains_;
  std::shared_ptr<Eigen::Array<double, kDOF, 1>> d_gains_;

  std::shared_ptr<Eigen::Matrix<double, kDOF, 1>> tau_coulomb_;

  std::shared_ptr<std::array<double, 6>> external_wrench_to_simulate_;
  std::shared_ptr<bool> has_external_wrench_to_simulate_;

  std::shared_ptr<Eigen::Matrix<double, 6, 1>> max_external_wrench_;
};

//////////////////////////////////////////////////////////////////////////////
class CartesianImpedanceNSPControlGenerator final : public JointBaseGenerator {
public:
    CartesianImpedanceNSPControlGenerator() = delete;
    CartesianImpedanceNSPControlGenerator(
                                 const std::shared_ptr<franka::Robot> &robot,
                                 const std::shared_ptr<franka::Model> &model,
                                 const rclcpp::Logger &logger,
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
                                 const bool &use_tracking_mode);
    CartesianImpedanceNSPControlGenerator(
                                 const std::shared_ptr<franka::Robot> &robot,
                                 const std::shared_ptr<franka::Model> &model,
                                 const rclcpp::Logger &logger,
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
                                 const bool &estimate_energy_tank);
    CartesianImpedanceNSPControlGenerator(
                             const std::shared_ptr<franka::Robot> &robot,
                             const std::shared_ptr<franka::Model> &model,
                             const rclcpp::Logger &logger,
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
                             const bool &estimate_energy_tank);

    bool control() override;

    void calculateNullSpaceTorque() const;

    void setTargetTransformationMatrix(const Eigen::Matrix4d &target_transform, const double &time);
    void setTargetTransformationMatrix(const Eigen::Matrix4d &target_transform);

    void getControlError(minder1_msgs::msg::ControlError &control_error) const;
    bool getEnergyEstimator(minder1_msgs::msg::EnergyEstimator &energy_estimator_information) const;

    void getNspTorque(sensor_msgs::msg::JointState &nsp_msg) const;
    void setDesiredWrench(const Eigen::Vector3d &desired_force, const Eigen::Vector3d &desired_torque) const;
    void setExternalWrench(const Eigen::Vector3d &external_force, const Eigen::Vector3d &external_torque) const;
    void setExternalWrenchToSimulate(const std::array<double, 6> &wrench_array) const;
    void setReliability(const double &reliability) const;

    bool get_active_mode_status() const {return is_in_active_mode_;};
    void set_active_mode_status(const bool &activate_active_mode){
            std::lock_guard<std::mutex> lock(*mtx_);
            is_in_active_mode_ = activate_active_mode;
            *is_mode_switch_ = true;
    };

protected:
    franka::Torques controlCallback(const franka::RobotState &robot_state,
                                    const franka::Duration &period) const;

    void updateControl(const franka::RobotState &robot_state) const;

    void updateControltoHome(const franka::RobotState &robot_state) const;

    void setStartState(const franka::RobotState &robot_state) const override;

private:
    static constexpr double kFenceMargin = 0.2;

    static constexpr std::array<double, kDOF> kFenceWeight{6, 6, 6, 6, 6, 4, 4};

    std::shared_ptr<std::chrono::steady_clock::time_point> start_time_;

    // std::shared_ptr<bool> is_zero_force_control_;
    std::shared_ptr<Eigen::MatrixXd> stiffness;
    std::shared_ptr<Eigen::MatrixXd> damping;
    std::shared_ptr<Eigen::Matrix<double, kDOF, 1>> residual_mass;
    std::shared_ptr<Eigen::VectorXd> prev_null_space_torque;
    std::shared_ptr<Eigen::VectorXd> cmd_null_space_torque;
    std::shared_ptr<Eigen::VectorXd> tau_task_;

    std::shared_ptr<Eigen::Matrix4d> target_transformation_matrix_to_regulate_;
    std::shared_ptr<bool> has_target_transformation_matrix_to_regulate;

    std::shared_ptr<std::array<double, 4>> control_error_;
    std::shared_ptr<std::array<double, 4>> energy_estimator_information;

    std::shared_ptr<Eigen::Matrix<double, kDOF, kDOF>> nullSpace;
    std::shared_ptr<Eigen::Matrix<double, 3, 3>> lambda_pos_;
    std::shared_ptr<Eigen::Matrix<double, 3, 3>> lambda_ori_;

    bool use_nsp_manipulation_optimization_;
    bool use_nsp_static_position_optimization_;
    bool use_mass_matrix_;
    bool is_in_active_mode_;
    bool use_tracking_mode_;
    bool estimate_energy_tank_;

    std::shared_ptr<bool> pause_admittance_controller_;
    std::shared_ptr<bool> is_mode_switch_;

    std::string nsp_type_;

    std::shared_ptr<std::mutex> mtx_;

    std::shared_ptr<std::array<double, 3>> motion_planner_pid_vel_;
    std::shared_ptr<std::array<double, 3>> motion_planner_pid_acc_;

    std::shared_ptr<CartesianMotionPlanner> cartesian_motion_planner_;
    std::shared_ptr<double> speed_factor_;
    std::shared_ptr<CartesianMotionOutput> cartesian_motion_output_;

    std::shared_ptr<AdmittanceController> admittance_controller_;
    std::shared_ptr<bool> use_admittance_controller_;

    std::shared_ptr<Eigen::Vector3d> desired_force_;
    std::shared_ptr<Eigen::Vector3d> desired_torque_;
    std::shared_ptr<Eigen::Vector3d> external_force_;
    std::shared_ptr<Eigen::Vector3d> external_torque_;
    std::shared_ptr<std::array<double, 6>> external_wrench_to_simulate_;
    std::shared_ptr<bool> has_desired_wrench_to_follow_;
    std::shared_ptr<bool> has_external_wrench_;
    std::shared_ptr<bool> has_external_wrench_to_simulate_;
    std::shared_ptr<bool> use_external_wrench_to_simulate_;

    std::shared_ptr<AdmittanceControllerOutput> admittance_controller_output_;
    std::shared_ptr<std::array<double, 6>> ka_;
    std::shared_ptr<std::array<double, 6>> ba_;
    std::shared_ptr<std::array<double, 6>> ma_;

    // Energy tank
    std::shared_ptr<EnergyTank> energy_tank_interface_;
    std::shared_ptr<double> reliability_;
    std::shared_ptr<bool> has_reliability_received_;
};
//////////////////////////////////////////////////////////////////////////////
class LeaderArmControlGenerator final : public JointBaseGenerator {
public:
    LeaderArmControlGenerator() = delete;
    LeaderArmControlGenerator(const std::shared_ptr<franka::Robot> &robot,
                              const std::shared_ptr<franka::Model> &model,
                              const rclcpp::Logger &logger,
                              const std::vector<double> &discount_factors,
                              const Eigen::VectorXd &home_position,
                              const Eigen::Matrix4d &home_transform_matrix);

    bool control() override;

    void setExternalWrenchToSimulate(const std::array<double, 6> &wrench_array);

protected:
    franka::Torques controlCallback(const franka::RobotState &robot_state,
                                    const franka::Duration &period) const;

    void updateControl(const franka::RobotState &robot_state) const;

private:
    static constexpr double kFenceMargin = 0.2;
    static constexpr std::array<double, kDOF> kFenceWeight{2, 2, 2, 2, 2, 1, 1};
    static constexpr std::array<double, kDOF> kFenceTorques{
      {1, 0, 0, 1, 0, 1, 1}};

    std::shared_ptr<std::chrono::steady_clock::time_point> start_time_;

    std::shared_ptr<bool> is_zero_force_control_;
    std::shared_ptr<Eigen::Array<double, kDOF, 1>> k_gains_;
    std::shared_ptr<Eigen::Array<double, kDOF, 1>> d_gains_;

    std::shared_ptr<std::array<double, 6>> external_wrench_to_simulate_;
    std::shared_ptr<bool> has_external_wrench_to_simulate_;

    std::shared_ptr<Eigen::Matrix<double, 6, 1>> max_external_wrench_;

    std::shared_ptr<Eigen::Matrix<double, kDOF, kDOF>> nullSpace;
    std::shared_ptr<Eigen::VectorXd> prev_null_space_torque;
    std::shared_ptr<Eigen::VectorXd> cmd_null_space_torque;
    void calculateNullSpaceTorque() const;
};

//////////////////////////////////////////////////////////////////////////////
class ImpedanceControlGenerator final : public JointBaseGenerator {
public:
  std::shared_ptr<Franka> arm_;
  ImpedanceControlGenerator() = delete;
  ImpedanceControlGenerator(const std::shared_ptr<franka::Robot> &robot,
                               const std::shared_ptr<franka::Model> &model,
                               const std::shared_ptr<Franka> &arm,
                               const rclcpp::Logger &logger,
                               const std::vector<double> &discount_factors,
                               const Eigen::VectorXd &home_position,
                               const Eigen::Matrix4d &home_transform_matrix);

  bool control() override;

  void setExternalWrenchToSimulate(const std::array<double, 6> &wrench_array);

  void start_read_loop();

  void start_control_loop();

  void read_loop();

  void ctrl_loop();

  void stop();

  bool getCurrentState(franka::RobotState &state);

protected:
  franka::Torques controlCallback(const franka::RobotState &robot_state,
                                  const franka::Duration &period);

  void updateControl(const franka::RobotState &robot_state);

  std::atomic<bool> is_controlling_;
  std::atomic<bool> is_reading_;
  std::mutex state_locker;

private:

  std::shared_ptr<std::chrono::steady_clock::time_point> start_time_;

  std::shared_ptr<std::array<double, 6>> external_wrench_to_simulate_;
  std::shared_ptr<bool> has_external_wrench_to_simulate_;

  std::shared_ptr<Eigen::Matrix<double, 6, 1>> max_external_wrench_;

};
//////////////////////////////////////////////////////////////////////////////

} // namespace minder1_franka_interface