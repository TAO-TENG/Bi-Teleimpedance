// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#pragma once

#include <chrono>
#include <rclcpp/callback_group.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <string>
#include <rclcpp/rate.hpp>

#include <franka/active_control.h>

#include <franka/control_tools.h>
#include <franka/model.h>
#include <franka/robot.h>

#include <franka_msgs/action/error_recovery.hpp>
#include <franka_msgs/srv/set_cartesian_stiffness.hpp>
#include <franka_msgs/srv/set_force_torque_collision_behavior.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>
#include <franka_msgs/srv/set_joint_stiffness.hpp>
#include <franka_msgs/srv/set_load.hpp>
#include <franka_msgs/srv/set_stiffness_frame.hpp>
#include <franka_msgs/srv/set_tcp_frame.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/vector3.h>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>

#include <minder1_msgs/action/execute_cartesian_pose.hpp>
#include <minder1_msgs/action/execute_joint_positions.hpp>
#include <minder1_msgs/action/execute_joint_waypoints.hpp>
#include <minder1_msgs/srv/set_intuitive_joint_discount_factors.hpp>
#include <minder1_msgs/srv/set_intuitive_joint_stiffness.hpp>
#include <minder1_msgs/srv/set_joint_discount_factors.hpp>
#include <minder1_msgs/msg/control_error.hpp>
#include <minder1_msgs/msg/energy_estimator.hpp>

#include "minder1_franka_interface/drake_interface.hpp"
#include "minder1_franka_interface/motion_generator.hpp"
#include "minder1_franka_interface/sri_interface.hpp"

#include <franka_model/franka_bringup.h>
#include "exp_interface/experiment_controller_base.h"
#include "exp_interface/experiment_factory.h"
#include "exp_interface/impedance_experiment_base.h"

namespace minder1_franka_interface {
using namespace std::chrono_literals;

class BaseInterface : public rclcpp::Node {
public:
  using JointState = sensor_msgs::msg::JointState;
  using Pose = geometry_msgs::msg::Pose;
  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using WrenchStamped = geometry_msgs::msg::WrenchStamped;
  using TransformStamped = geometry_msgs::msg::TransformStamped;
  using JointTrajectory = trajectory_msgs::msg::JointTrajectory;
  using DisplayTrajectory = moveit_msgs::msg::DisplayTrajectory;
  using JointTrajectoryPoint = trajectory_msgs::msg::JointTrajectoryPoint;
  using Marker = visualization_msgs::msg::Marker;
  using Point = geometry_msgs::msg::Point;
  using Vector3 = geometry_msgs::msg::Vector3;
  using ControlError = minder1_msgs::msg::ControlError;
  using EnergyEstimator = minder1_msgs::msg::EnergyEstimator;

  using SetIntuitiveJointStiffness =
      minder1_msgs::srv::SetIntuitiveJointStiffness;
  using SetJointDiscountFactors = minder1_msgs::srv::SetJointDiscountFactors;
  using SetIntuitiveJointDiscountFactors =
      minder1_msgs::srv::SetIntuitiveJointDiscountFactors;

  BaseInterface();

  ~BaseInterface() override = default;

  virtual void control() = 0;

  void publishJointStates();

  void publishEEPose() const;

  void publishExternalWrench() const;

  /**
   * Sets the impedance for each joint in the internal controller.
   *
   * User-provided torques are not affected by this setting.
   *
   * @param[in] req
   * franka_msgs::srv::SetJointStiffness::Request::SharedPtr requests with
   * JointStiffness values
   *
   * @throw CommandException if the Control reports an error.
   * @throw NetworkException if the connection is lost, e.g. after a timeout.
   */
  void setJointStiffness(
      const franka_msgs::srv::SetJointStiffness::Request::SharedPtr &req);

  void setIntuitiveJointStiffnessCb(
      const SetIntuitiveJointStiffness::Request::SharedPtr &request,
      const SetIntuitiveJointStiffness::Response::SharedPtr &response);

  /**
   * Sets the Cartesian stiffness (for x, y, z, roll, pitch, yaw) in the
   * internal controller.
   *
   * The values set using Robot::SetCartesianStiffness are used in the direction
   * of the stiffness frame, which can be set with Robot::setK.
   *
   * Inputs received by the torque controller are not affected by this setting.
   *
   * @param[in] req
   * franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr request
   * @throw CommandException if the Control reports an error.
   * @throw NetworkException if the connection is lost, e.g. after a timeout.
   */
  void setCartesianStiffness(
      const franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr &req);

  /**
   * Sets dynamic parameters of a payload.
   *
   * @note
   * This is not for setting end effector parameters, which have to be set in
   * the administrator's interface.
   *
   * @param[in] req
   * franka_msgs::srv::SetLoad::Request::SharedPtr request
   *
   * @throw CommandException if the Control reports an error.
   */
  void setLoad(const franka_msgs::srv::SetLoad::Request::SharedPtr &req);

  /**
   * Sets the transformation \f$^{NE}T_{EE}\f$ from nominal end effector to end
   * effector frame.
   *
   * The transformation matrix is represented as a vectorized 4x4 matrix in
   * column-major format.
   *
   * @param[in] req
   * franka_msgs::srv::SetTCPFrame::Request::SharedPtr request
   *
   * @throw CommandException if the Control reports an error.
   * @throw NetworkException if the connection is lost, e.g. after a timeout.
   */
  void
  setTCPFrame(const franka_msgs::srv::SetTCPFrame::Request::SharedPtr &req);

  /**
   * Sets the transformation \f$^{EE}T_K\f$ from end effector frame to stiffness
   * frame.
   *
   * The transformation matrix is represented as a vectorized 4x4 matrix in
   * column-major format.
   *
   * @param[in] req
   * franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr request.
   *
   * @throw CommandException if the Control reports an error.
   * @throw NetworkException if the connection is lost, e.g. after a timeout.
   *
   */
  void setStiffnessFrame(
      const franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr &req);

  /**
   * Changes the collision behavior.
   *
   * Set common torque and force boundaries for acceleration/deceleration and
   * constant velocity movement phases.
   *
   * Forces or torques between lower and upper threshold are shown as contacts
   * in the RobotState. Forces or torques above the upper threshold are
   * registered as collision and cause the robot to stop moving.
   *
   * @param[in] req
   * franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::SharedPtr
   * request
   *
   * @throw CommandException if the Control reports an error.
   * @throw NetworkException if the connection is lost, e.g. after a timeout.
   */
  void setForceTorqueCollisionBehavior(
      const franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::
          SharedPtr &req);

  /**
   * Changes the collision behavior.
   *
   * Set separate torque and force boundaries for acceleration/deceleration and
   * constant velocity movement phases.
   *
   * Forces or torques between lower and upper threshold are shown as contacts
   * in the RobotState. Forces or torques above the upper threshold are
   * registered as collision and cause the robot to stop moving.
   *
   * @param[in] req
   * franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr request.
   *
   * @throw CommandException if the Control reports an error.
   * @throw NetworkException if the connection is lost, e.g. after a timeout.
   */
  void setFullCollisionBehavior(
      const franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr
          &req);

protected:
  std::string robot_ip_;
  std::string arm_id_;

  std::string pose_frame_id_;
  Eigen::Matrix4d m_o_to_base;

  rclcpp::Logger logger_;

  std::shared_ptr<franka::Robot> robot_;
  std::shared_ptr<franka::Model> model_;

  franka::RobotState current_state_;

  std::vector<double> discount_factors_;

  std::string initial_joint_position_type_;

  std::shared_ptr<DrakeInterface> drake_interface_;
  //  std::string arm_base_frame_;
  //  std::string arm_ee_frame_;
  //
  //  tf2_ros::Buffer tf_buffer_;
  //  tf2_ros::TransformListener tf_listener_;
  //
  //  ros::Subscriber joint_cmd_subscriber_;
  //  ros::Subscriber cartesian_cmd_subscriber_;
  //
  std::shared_ptr<std::vector<std::string>> joint_names_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr
      joint_states_publisher_;

  rclcpp::Publisher<PoseStamped>::SharedPtr cartesian_pose_publisher_;

  rclcpp::Publisher<PoseStamped>::SharedPtr cartesian_ee_pose_to_world_publisher_;

  rclcpp::Publisher<PoseStamped>::SharedPtr cartesian_pose_to_torso_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr external_wrench_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr external_raw_wrench_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr external_wrench_to_world_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr external_wrench_to_link0_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr external_ee_wrench_to_link0_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr sensor_wrench_filtered_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr sensor_wrench_raw_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr sensor_flange_wrench_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr sensor_wrench_to_world_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr sensor_ee_wrench_to_link0_publisher_;

  rclcpp::Publisher<WrenchStamped>::SharedPtr sensor_wrench_to_link0_publisher_;

  rclcpp::Publisher<Marker>::SharedPtr cartesian_flange_pos_publisher;

  rclcpp::Publisher<Marker>::SharedPtr cartesian_flange_z_axis_publisher;

  std::shared_ptr<double> external_wrench_decay_factor_;

  rclcpp::Subscription<TransformStamped>::SharedPtr
      relative_transform_commands_subscriber_;

  Eigen::VectorXd homeJointArray_;

  Eigen::Matrix4d homeTransformMatrix_;

  virtual bool readOnce() = 0;

  void
  displayJointTrajectoryInRViz(const JointTrajectory &joint_trajectory) const;

  std::shared_ptr<rclcpp::Rate> rate_;
  size_t ros_rate_;

private:
  rclcpp::Publisher<DisplayTrajectory>::SharedPtr display_trajectory_publisher_;

  std::shared_ptr<JointState> current_full_joint_state_;
  rclcpp::Subscription<JointState>::SharedPtr full_js_subscriber_;

  std::mutex write_mutex_;

  std::shared_ptr<bool> is_wrench_sensor_available_;
  std::shared_ptr<SRIInterface> sri_interface_;

  bool effort_interface_active_{false};
  bool joint_velocity_interface_active_{false};
  bool joint_position_interface_active_{false};
  bool cartesian_velocity_interface_active_{false};
  bool cartesian_pose_interface_active_{false};

  bool torque_command_rate_limiter_active_{true};
  bool velocity_command_rate_limit_active_{false};

  bool cartesian_velocity_command_rate_limit_active_{false};
  bool cartesian_velocity_low_pass_filter_active_{false};

  bool cartesian_pose_low_pass_filter_active_{false};
  bool cartesian_pose_command_rate_limit_active_{false};

  bool joint_position_command_rate_limit_active_{true};
  bool joint_position_command_low_pass_filter_active_{true};

  double low_pass_filter_cut_off_freq{100.0};

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr
      get_joint_positions_service_;

  rclcpp::Service<SetIntuitiveJointStiffness>::SharedPtr
      set_intuitive_joint_stiffness_service_;

  rclcpp::Service<franka_msgs::srv::SetJointStiffness>::SharedPtr
      set_joint_stiffness_service_;
  rclcpp::Service<franka_msgs::srv::SetCartesianStiffness>::SharedPtr
      set_cartesian_stiffness_service_;
  rclcpp::Service<franka_msgs::srv::SetLoad>::SharedPtr set_load_service_;
  rclcpp::Service<franka_msgs::srv::SetTCPFrame>::SharedPtr
      set_tcp_frame_service_;
  rclcpp::Service<franka_msgs::srv::SetStiffnessFrame>::SharedPtr
      set_stiffness_frame_service_;
  rclcpp::Service<franka_msgs::srv::SetForceTorqueCollisionBehavior>::SharedPtr
      set_force_torque_collision_behavior_service_;
  rclcpp::Service<franka_msgs::srv::SetFullCollisionBehavior>::SharedPtr
      set_full_collision_behavior_service_;

  rclcpp_action::Server<franka_msgs::action::ErrorRecovery>::SharedPtr
      error_recovery_action_server_;

  void fullJointStatesCb(const JointState &msg);

  virtual void relativeTransformCommandsCb(const TransformStamped &msg) = 0;

  /**
   * @brief Preprocessing includes rate limiting and low pass filtering, if
   * activated
   *
   * @param cartesian_velocities cartesian velocity in libfranka format
   *
   * @return franka::CartesianVelocities filtered and limit-rated
   * cartesian_velocities
   */
  franka::CartesianVelocities preProcessCartesianVelocities(
      const franka::CartesianVelocities &cartesian_velocities) const;

  /**
   * @brief Preprocessing includes low pass filtering, if activated
   *
   * @param cartesian_pose cartesian pose in libfranka format
   *
   * @return franka::CartesianPose filtered and limit-rated cartesian_pose
   */
  franka::CartesianPose
  preProcessCartesianPose(const franka::CartesianPose &cartesian_pose) const;

  /**
   * @brief generic templated param setter function
   *
   * @param param_setter_function: std::function<void(request_type)> makes the
   * call to the robot class which take the request type
   * @param request franka_msgs::srv set parameter request type
   * @param response franka_msgs::srv set parameter response type
   */
  template <typename request_type, typename response_type>
  void setGenericRobotParam(
      const std::function<void(request_type)> &param_setter_function,
      const request_type &request, const response_type &response) {
    try {
      param_setter_function(request);
      response->success = true;
    } catch (const franka::CommandException &command_exception) {
      RCLCPP_ERROR(this->get_logger(),
                   "Command exception thrown during parameter setting %s",
                   command_exception.what());
      response->success = false;
      response->error = "command exception error";
    } catch (const franka::NetworkException &network_exception) {
      RCLCPP_ERROR(this->get_logger(),
                   "Network exception thrown during parameter setting %s",
                   network_exception.what());
      response->success = false;
      response->error = "network exception error";
    }
  }

  void getJointPositionsCallback(
      const std_srvs::srv::Trigger::Request::SharedPtr &request,
      const std_srvs::srv::Trigger::Response::SharedPtr &response);

  /**
   * @brief Callback function for set_joint_stiffness service
   *
   * @param request shared_ptr to setJointStiffness service msgs request
   * @param response shared_ptr to setJointStiffness service msgs response
   */
  void setJointStiffnessCallback(
      const franka_msgs::srv::SetJointStiffness::Request::SharedPtr &request,
      const franka_msgs::srv::SetJointStiffness::Response::SharedPtr &response);

  /**
   * @brief Callback function for set_cartesian_stiffness service
   *
   * @param request shared_ptr to SetCartesianStiffness service msgs request
   * @param response shared_ptr to SetCartesianStiffness service msgs response
   */
  void setCartesianStiffnessCallback(
      const franka_msgs::srv::SetCartesianStiffness::Request::SharedPtr
          &request,
      const franka_msgs::srv::SetCartesianStiffness::Response::SharedPtr
          &response);

  /**
   * @brief Callback function for set_cartesian_stiffness service
   *
   * @param request shared_ptr to SetCartesianStiffness service msgs request
   * @param response shared_ptr to SetCartesianStiffness service msgs response
   */
  void setTCPFrameCallback(
      const franka_msgs::srv::SetTCPFrame::Request::SharedPtr &request,
      const franka_msgs::srv::SetTCPFrame::Response::SharedPtr &response);

  /**
   * @brief Callback function for set_stiffness_frame service
   *
   * @param request shared_ptr to SetStiffnessFrame service msgs request
   * @param response shared_ptr to SetStiffnessFrame service msgs response
   */
  void setStiffnessFrameCallback(
      const franka_msgs::srv::SetStiffnessFrame::Request::SharedPtr &request,
      const franka_msgs::srv::SetStiffnessFrame::Response::SharedPtr &response);

  /**
   * @brief Callback function for set_force_torque_collision_behavior service
   *
   * @param request shared_ptr to SetForceTorqueCollisionBehavior service msgs
   * request
   * @param response shared_ptr to SetForceTorqueCollisionBehavior service msgs
   * response
   */
  void setForceTorqueCollisionBehaviorCallback(
      const franka_msgs::srv::SetForceTorqueCollisionBehavior::Request::
          SharedPtr &request,
      const franka_msgs::srv::SetForceTorqueCollisionBehavior::Response::
          SharedPtr &response);

  /**
   * @brief Callback function for set_full_collision_behavior service
   *
   * @param request shared_ptr to SetFullCollisionBehavior service msgs request
   * @param response shared_ptr to SetFullCollisionBehavior service msgs
   * response
   */
  void setFullCollisionBehaviorCallback(
      const franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr
          &request,
      const franka_msgs::srv::SetFullCollisionBehavior::Response::SharedPtr
          &response);

  /**
   * @brief Callback function for set_load_callback service
   *
   * @param request shared_ptr to SetLoad service msgs request
   * @param response shared_ptr to SetLoad service msgs response
   */
  void setLoadCallback(
      const franka_msgs::srv::SetLoad::Request::SharedPtr &request,
      const franka_msgs::srv::SetLoad::Response::SharedPtr &response);

  /**
   * @brief Callback function for the error recovery action server
   *
   * @param goal_handle The goal handle for the error recovery action
   */
  auto errorRecoveryAction(
      const std::shared_ptr<
          rclcpp_action::ServerGoalHandle<franka_msgs::action::ErrorRecovery>>
          &goal_handle) const -> void;
};

//////////////////////////////////////////////////////////////////////////////
class JointPositionsInterface : public BaseInterface {
public:
  JointPositionsInterface();

  void control() override;

  bool readOnce() override;

  virtual void initializeGenerator();

protected:
  constexpr static std::array<double, 7> normal_vel_discounts_{
      0.15, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4};
  constexpr static std::array<double, 7> normal_acc_discounts_{
      0.15, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4};
  constexpr static std::array<double, 7> normal_jerk_discounts_{
      0.1, 0.15, 0.15, 0.15, 0.3, 0.3, 0.3};
  constexpr static std::array<double, 7> slow_vel_discounts_{
      0.15, 0.15, 0.15, 0.15, 0.15, 0.15, 0.15};
  constexpr static std::array<double, 7> slow_acc_discounts_{
      0.0375, 0.05, 0.05, 0.05, 0.1, 0.1, 0.1};
  constexpr static std::array<double, 7> slow_jerk_discounts_{
      0.0375, 0.05, 0.05, 0.05, 0.1, 0.1, 0.1};
  constexpr static std::array<double, 7> fast_vel_discounts_{
      0.25, 0.3, 0.3, 0.3, 0.5, 0.5, 0.5};
  constexpr static std::array<double, 7> fast_acc_discounts_{
      0.2, 0.25, 0.25, 0.25, 0.45, 0.45, 0.45};
  constexpr static std::array<double, 7> fast_jerk_discounts_{
      0.2, 0.2, 0.2, 0.2, 0.4, 0.4, 0.4};

  rclcpp::Subscription<JointState>::SharedPtr joint_commands_subscriber_;

  rclcpp::CallbackGroup::SharedPtr control_action_callback_group_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr
      cancel_action_subscriber_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pause_action_subscriber_;

  rclcpp::Service<minder1_msgs::srv::SetJointDiscountFactors>::SharedPtr
      set_joint_discount_factors_service_;

  rclcpp::Service<SetIntuitiveJointDiscountFactors>::SharedPtr
      set_intuitive_joint_discount_factors_service_;

private:
  std::shared_ptr<bool> cancel_action_flag_;
  std::shared_ptr<bool> pause_action_flag_;

  rclcpp_action::Server<minder1_msgs::action::ExecuteJointPositions>::SharedPtr
      execute_joint_positions_action_server_;

  rclcpp_action::Server<minder1_msgs::action::ExecuteJointWaypoints>::SharedPtr
      execute_joint_waypoints_action_server_;

  std::shared_ptr<JointPositionsMotionGenerator> generator_;

  std::shared_ptr<Eigen::Matrix4d> relative_transform_anchor_;

  virtual void jointCommandsCb(const JointState &msg) const;

  void relativeTransformCommandsCb(const TransformStamped &msg) override;

  /**
   * @brief Handles the execution of joint positions action requests.
   *
   * This function processes a request to move the robot's joints to specified
   * target positions based on the action goal. It supports three types of
   * goals: absolute, relative, and home position. The function sets the target
   * state for the motion generator and waits until the joints reach the target
   * positions within a given tolerance or aborts if an error occurs or the goal
   * cannot be reached.
   *
   * @param goal_handle A shared pointer to the ServerGoalHandle for the
   * ExecuteJointPositions action, which contains the action goal and allows
   * sending feedback, results, and handling the goal lifecycle.
   *
   * @return void This function does not return a value but affects the
   * state of the goal handle by succeeding or aborting it.
   *
   * @details
   * - Depending on the goal type (`ABSOLUTE`, `RELATIVE`, or `HOME`), it sets
   * the `joint_position_commands` accordingly:
   *   - For `ABSOLUTE`: Copies the goal positions directly.
   *   - For `RELATIVE`: Adds the goal positions to the current joint positions.
   *   - For `HOME`: Sets predefined home position values.
   * - If the goal type is unknown, logs an error and aborts the goal.
   *
   * @throws franka::CommandException Thrown when there is a command-related
   * error during execution.
   * @throws franka::NetworkException Thrown when there is a network
   * communication error.
   */
  auto executeJointPositionsAction(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<
          minder1_msgs::action::ExecuteJointPositions>> &goal_handle) -> void;

  auto executeJointWaypointsAction(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<
          minder1_msgs::action::ExecuteJointWaypoints>> &goal_handle) -> void;

  /**
   * @brief Waits until the robot's joint positions reach the specified target
   * positions within a given tolerance.
   *
   * This function continuously monitors the current joint positions of the
   * robot and checks if they have reached the target positions within the
   * allowed tolerance. It will return true if all joints meet the target
   * positions within the tolerance and within a predefined timeout period (10
   * seconds). If the robot does not reach the target positions within this
   * time, or if the ROS system state becomes non-ok, it returns false.
   *
   * @param joint_position_commands A constant reference to an array of double
   * precision floating-point numbers representing the target positions for each
   * joint (size kDOF).
   * @param tolerance A constant reference to a double precision floating-point
   * number specifying the maximum allowable deviation from the target positions
   * for each joint.
   * @param timeout A constant reference to a double precision floating-point
   * number specifying the maximum amount of time (in seconds) to wait for the
   * target positions to be reached. Default is 10 seconds.
   *
   * @return bool Returns true if the target joint positions
   * are reached within the tolerance and timeout, otherwise returns false.
   */
  bool
  waitUntilFinished(const std::array<double, kDOF> &joint_position_commands,
                    const double &tolerance, const double &timeout = 10.0);

  virtual void setJointDiscountFactorsCb(
      const SetJointDiscountFactors::Request::SharedPtr &request,
      const SetJointDiscountFactors::Response::SharedPtr &response) const;

  virtual void setIntuitiveJointDiscountFactorsCb(
      const SetIntuitiveJointDiscountFactors::Request::SharedPtr &request,
      const SetIntuitiveJointDiscountFactors::Response::SharedPtr &response)
      const;
};

//////////////////////////////////////////////////////////////////////////////
class JointVelocitiesInterface final : public JointPositionsInterface {
public:
  JointVelocitiesInterface() = default;
  ~JointVelocitiesInterface() override = default;

  void control() override;

  bool readOnce() override;

  void initializeGenerator() override;

private:
  std::shared_ptr<JointVelocitiesMotionGenerator> generator_;

  void jointCommandsCb(const JointState &msg) const override;

  void setJointDiscountFactorsCb(
      const minder1_msgs::srv::SetJointDiscountFactors::Request::SharedPtr
          &request,
      const minder1_msgs::srv::SetJointDiscountFactors::Response::SharedPtr
          &response) const override;
};

//////////////////////////////////////////////////////////////////////////////
class JointTorquesInterface final : public JointPositionsInterface {
public:
  JointTorquesInterface();

  void control() override;

  bool readOnce() override;

  void initializeGenerator() override;

private:
  std::shared_ptr<JointTorquesControlGenerator> generator_;

  void jointCommandsCb(const JointState &msg) const override;

  rclcpp::Subscription<WrenchStamped>::SharedPtr external_wrench_subscriber_;
  void externalWrenchCb(const WrenchStamped &msg) const;
};

//////////////////////////////////////////////////////////////////////////////
class CartesianPoseInterface final : public BaseInterface {
public:
  CartesianPoseInterface();

  void control() override;

  bool readOnce() override;

private:
  rclcpp_action::Server<minder1_msgs::action::ExecuteCartesianPose>::SharedPtr
      execute_cartesian_pose_action_server_;

  void relativeTransformCommandsCb(const TransformStamped &msg) override;

  auto executeCartesianPoseAction(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<
          minder1_msgs::action::ExecuteCartesianPose>> &goal_handle) -> void;
};

//////////////////////////////////////////////////////////////////////////////
class CartesianVelocityInterface final : public BaseInterface {
public:
  CartesianVelocityInterface();

  void control() override;

  bool readOnce() override;

private:
  void relativeTransformCommandsCb(const TransformStamped &msg) override;
};

//////////////////////////////////////////////////////////////////////////////
class CartesianPoseWithNSPTorquesInterface final : public JointPositionsInterface {
public:
    CartesianPoseWithNSPTorquesInterface();

    void control() override;

    bool readOnce() override;

    void initializeGenerator() override;

private:
    std::shared_ptr<CartesianImpedanceNSPControlGenerator> generator_;

    void jointCommandsCb(const JointState &msg) const override;

    rclcpp::Subscription<PoseStamped>::SharedPtr cartesian_pose_cmd_subscriber_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr active_mode_cmd_subscriber_;
    rclcpp::Subscription<WrenchStamped>::SharedPtr desired_wrench_subscriber_;
    rclcpp::Subscription<WrenchStamped>::SharedPtr sensor_wrench_to_world_subscriber_;
    rclcpp::Subscription<WrenchStamped>::SharedPtr external_simulated_wrench_subscriber_;
    rclcpp::Subscription<Vector3>::SharedPtr reliability_subscriber_;

    rclcpp::Publisher<ControlError>::SharedPtr control_error_publisher_;
    rclcpp::Publisher<JointState>::SharedPtr nsp_torque_publisher_;
    rclcpp::Publisher<EnergyEstimator>::SharedPtr energy_estimator_publisher_;

    rclcpp::Publisher<Vector3>::SharedPtr lambda_publisher;
    rclcpp::Publisher<Vector3>::SharedPtr port_power_publisher;
    rclcpp::Publisher<Vector3>::SharedPtr coefficient_energy_level_percentage_publisher;

    std::shared_ptr<Eigen::Matrix4d> cur_target_transform;

    void cartesianPoseCommandsCb(const PoseStamped &msg) const;

    void desiredWrenchCb(const WrenchStamped &msg) const;

    void externalWrenchCb(const WrenchStamped &msg) const;

    void externalSimulatedWrenchCb(const WrenchStamped &msg) const;

    void activeModeCb(const std_msgs::msg::Bool &msg) const;

    void reliabilityCb(const Vector3 &msg) const;

    bool use_ideal_action_speed_;

    std::shared_ptr<rclcpp::Time> last_action_timestamp_;

    std::shared_ptr<std::vector<double>> action_intervals_;

    std::shared_ptr<double> avg_action_interval;

    const size_t window_size_;

    bool use_admittance_controller_;
    bool use_energy_tank_;
    bool estimate_energy_tank_;

    std::shared_ptr<EnergyTank> energy_tank_ptr;
};

//////////////////////////////////////////////////////////////////////////////
class LeaderArmControlInterface final : public JointPositionsInterface {
public:
    LeaderArmControlInterface();

    void control() override;

    bool readOnce() override;

    void initializeGenerator() override;

private:
    std::shared_ptr<LeaderArmControlGenerator> generator_;

    void jointCommandsCb(const JointState &msg) const override;

    rclcpp::Subscription<WrenchStamped>::SharedPtr external_wrench_subscriber_;
    void externalWrenchCb(const WrenchStamped &msg) const;
};

//////////////////////////////////////////////////////////////////////////////
class ImpedanceInterface final : public JointPositionsInterface {
public:
  std::shared_ptr<Franka> arm_;

  bool varibale_impedance_active_;

  ImpedanceInterface();

  void control() override;

  bool readOnce() override;

  void initializeGenerator() override;

private:
  std::shared_ptr<ImpedanceControlGenerator> generator_;

  std::shared_ptr<rclcpp::Time> last_action_timestamp_;
  std::shared_ptr<std::vector<double>> action_intervals_;
  std::shared_ptr<double> avg_action_interval;

  std::shared_ptr<ImpedanceExperimentBase> experiment_;

  ::Pose external_target_pose_;

  Eigen::Matrix<double, 6, 1> external_target_wrench_;
  Eigen::Matrix<double, 6, 1> external_target_velocity_;

  void jointCommandsCb(const JointState &msg) const override;

  rclcpp::Subscription<WrenchStamped>::SharedPtr external_wrench_subscriber_;
  rclcpp::Subscription<WrenchStamped>::SharedPtr external_velocity_subscriber_;
  rclcpp::Subscription<PoseStamped>::SharedPtr tcp_pose_cmd_subscriber_;
  rclcpp::Publisher<PoseStamped>::SharedPtr tcp_pose_publisher_;

  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr tcp_cmd_wrench_subscriber_;
  rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr tcp_cmd_velocity_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr tcp_external_wrench_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr tcp_velocity_publisher_;

  void wrenchCommandsCb(const geometry_msgs::msg::WrenchStamped &msg);
  void velocityCommandsCb(const geometry_msgs::msg::WrenchStamped &msg);

  void externalWrenchCb(const WrenchStamped &msg) const;

  void cartesianPoseCommandsCb(const PoseStamped &msg);

  void handleControlStartup(ExperimentControllerBase* experiment);

};

//////////////////////////////////////////////////////////////////////////////

} // namespace minder1_franka_interface
