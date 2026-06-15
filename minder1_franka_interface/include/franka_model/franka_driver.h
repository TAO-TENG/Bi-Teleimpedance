//
// Created by clover on 2024/12/17.
//

#ifndef FRANKA_DRIVER_H
#define FRANKA_DRIVER_H

// #include <joint_limits_interface/joint_limits_urdf.h>
#include <joint_limits/joint_limits_urdf.hpp>
#include <rclcpp/rclcpp.hpp>
#include <urdf_parser/urdf_parser.h>


#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/robot.h>

// #include <frankx/frankx.hpp>
// #include <frankx/motion_generator.hpp>
#include <movex/motion/motion_cartesian.hpp>
#include <movex/motion/motion_impedance.hpp>
#include <movex/robot/motion_data.hpp>
#include <movex/robot/robot_state.hpp>

#include <cmath>
#include <utility>
#include <control_msgs/FollowJointTrajectoryAction.h>

#include "sensor_msgs/JointState.h"
#include "trajectory_msgs/JointTrajectory.h"

#include <mutex>


namespace curi {

template <typename T>
inline void logWarningList(const T& list, const std::string& title = "List in focus:") {
  ROS_WARN_STREAM(title << " In total " << list.size() << " values");
  for (size_t idx = 0; idx < list.size(); ++idx) {
    ROS_WARN_STREAM(list[idx]);
  }
}

class JointLimitTorqueRegulator {
 public:
  explicit JointLimitTorqueRegulator(const ros::NodeHandle& nh,
                                     std::array<std::string, 7> joint_names,
                                     double position_margin = 0.3,
                                     double torque_margin = 5.) {
    limit_initialized_ = new bool(true);
    joint_names_ = new std::array<std::string, 7>(joint_names);
    position_margin_ = new double(position_margin);
    torque_margin_ = new double(torque_margin);
    joint_limits_ = new std::array<joint_limits_interface::JointLimits, 7>();
    soft_joint_limits_ = new std::vector<joint_limits_interface::SoftJointLimits>();

    *limit_initialized_ = false;

    // std::string robot_description;
    // if (!nh.getParam("robot_description", robot_description)) {
    //   *limit_initialized_ = false;
    //   ROS_WARN("Failed to get URDF string from /robot_description, TorqueRegulator is disabled");
    //   return;
    // }
    //
    // std::shared_ptr<urdf::ModelInterface> urdf = urdf::parseURDFFile(robot_description);
    //
    // for (int i = 0; i < joint_names.size(); ++i) {
    //   joint_limits_interface::JointLimits limits;
    //   joint_limits_interface::SoftJointLimits soft_limits;
    //
    //   urdf::JointConstSharedPtr urdf_joint = urdf->getJoint(joint_names[i]);
    //
    //   // Assume hard limits are always exist but use soft limits if they are presented
    //   if (getJointLimits(urdf_joint, limits)) {
    //     (*joint_limits_)[i] = limits;
    //     ROS_INFO("Joint %s: torque hard limit is set as: %f N", joint_names[i].c_str(), limits.max_effort);
    //   } else {
    //     ROS_ERROR("Limits of joint %s is not found", joint_names[i].c_str());
    //     *limit_initialized_ = false;
    //     break;
    //   }
    //   if (getSoftJointLimits(urdf_joint, soft_limits)) {
    //     soft_joint_limits_->push_back(soft_limits);
    //   }
    // }
    // ROS_WARN("Successfully got the joint limits: hard limits (%lu), soft_limits (%zu)", joint_limits_->size(),
    //          soft_joint_limits_->size());
  }

  void regulate(const franka::RobotState& robot_state,
                const Eigen::VectorXd& tau_task,
                Eigen::VectorXd& tau_regulated) {
    if (!*limit_initialized_) {
      tau_regulated = tau_task;
      return;
    }

    for (int i = 0; i < joint_names_->size(); ++i) {
      double q = robot_state.q[i];
      double tau_gain = calculateGain(q, i, tau_task[i]);
      tau_regulated[i] = tau_gain;
    }
  }

 protected:
  std::array<joint_limits_interface::JointLimits, 7>* joint_limits_;
  std::vector<joint_limits_interface::SoftJointLimits>* soft_joint_limits_;
  std::array<std::string, 7>* joint_names_;

 private:
  bool* limit_initialized_;
  double* position_margin_;
  double* torque_margin_;

  double calculateGain(double q, int i, double tau, double scale = 100.) {
    double tau_gain, q_gain;
    joint_limits_interface::JointLimits limits = (*joint_limits_)[i];

    if (soft_joint_limits_->size() == 7) {
      auto soft_limits = (*soft_joint_limits_)[i];
      if (q > soft_limits.max_position - *position_margin_) {
        q_gain = q - (soft_limits.max_position - *position_margin_);
        tau_gain = tau - scale * q_gain * q_gain;
        ROS_WARN_THROTTLE(0.1, "Joint %d is reaching the + soft position, regulating torque from %f to %f", i, tau,
                          tau_gain);
      } else if (q < soft_limits.min_position + *position_margin_) {
        q_gain = soft_limits.min_position + *position_margin_ - q;
        tau_gain = tau + scale * q_gain * q_gain;
        ROS_WARN_THROTTLE(0.1, "Joint %d is reaching the - soft position, regulating torque from %f to %f", i, tau,
                          tau_gain);
      } else {
        tau_gain = tau;
      }
    } else {
      if (!limits.has_position_limits) {
        ROS_ERROR_THROTTLE(3, "Got no position limit for joint %s", (*joint_names_)[i].c_str());
        return tau;
      }
      if (q > limits.max_position - *position_margin_) {
        q_gain = q - (limits.max_position - *position_margin_);
        tau_gain = tau - scale * q_gain * q_gain;
        ROS_WARN_THROTTLE(0.1, "Joint %d is reaching the + position, regulating torque from %f to %f", i, tau,
                          tau_gain);
      } else if (q < limits.min_position + *position_margin_) {
        q_gain = limits.min_position + *position_margin_ - q;
        tau_gain = tau + scale * q_gain * q_gain;
        ROS_WARN_THROTTLE(0.1, "Joint %d is reaching the - position, regulating torque from %f to %f", i, tau,
                          tau_gain);
      } else {
        tau_gain = tau;
      }
    }

    if (limits.has_effort_limits) {
      if (tau_gain > limits.max_effort - *torque_margin_) {
        ROS_WARN_THROTTLE(3, "Joint %s is reaching the + torque limit %f with a safe margin %f",
                          (*joint_names_)[i].c_str(), limits.max_effort, *torque_margin_);
        tau_gain = limits.max_effort - *torque_margin_;
      }
      if (tau_gain < -limits.max_effort + *torque_margin_) {
        ROS_WARN_THROTTLE(3, "Joint %s is reaching the - torque limit %f with a safe margin %f",
                          (*joint_names_)[i].c_str(), limits.max_effort, *torque_margin_);
        tau_gain = -limits.max_effort + *torque_margin_;
      }
    }
    return tau_gain;
  }
};


/**
 * MotionGeneratorBase
 * The base class for all 4 motion generators.
 */
class MotionGeneratorBase : public frankx::MotionGenerator {
public:
  explicit MotionGeneratorBase() = delete;
  explicit MotionGeneratorBase(std::string robot_ip, double dynamic_rel) {
    try {
      // Create the robot handle and set its behaviors
      robot_ = std::make_shared<frankx::Robot>(std::move(robot_ip));
      if(bool(robot_->readOnce().current_errors)) {
        if (!robot_->recoverFromErrors()) {
          ROS_ERROR_STREAM("Error still persist after a recovery from errors");
        }
      }

      robot_->setTorqueForceLimits(500., 500., 200.);

      // The optional behaviors set the impedance of the internal joint impedance and
      // Cartesian impedance controllers. These settings only affect motion generators.
      robot_->setOptionalBehavior();
      robot_->setDynamicRel(dynamic_rel);

      // Create the object to store the robot state
      state_locker.lock();
      robot_state_ = std::make_shared<franka::RobotState>(robot_->readOnce());
      state_locker.unlock();

      // Create the object to store the robot model
      model_ = std::make_shared<franka::Model>(robot_->loadModel());
    } catch (const franka::Exception& e) {
      throw std::runtime_error(e.what());
    }

    // Create the object to record the elapsed time since the generator start functioning
    elapsed_time_ = std::make_shared<double>(0.0);
  }

  /**
   * Retrieve the current robot state by copying from the internal updated state.
   * @retval robot_state Robot state to retrieve.
   * @return True if successfully retrieved the state, false otherwise.
   */
  bool get(franka::RobotState& robot_state) {
    state_locker.lock();
    robot_state = *robot_state_;
    state_locker.unlock();
    return true;
  }

  virtual void set(const std::array<double, 7>& joint_positions, const std::array<double, 7>& joint_velocities) {
  }

  virtual void set(const std::array<double, 7>& cartesian_pose) {

  }

  virtual bool control() = 0;

  virtual bool waitUntilFinished() = 0;

protected:

  std::atomic<bool> is_controlling_;

  std::atomic<bool> is_reading_;

  std::shared_ptr<frankx::Robot> robot_;

  std::shared_ptr<franka::RobotState> robot_state_;

  std::mutex state_locker;

  std::shared_ptr<franka::Model> model_;

  std::shared_ptr<double> elapsed_time_;

};


/**
 * ControlGeneratorBase
 * The base class for the two torques generators.
 */
class ControlGeneratorBase : public MotionGeneratorBase, public JointLimitTorqueRegulator {
 public:

  std::chrono::high_resolution_clock::time_point last_time = std::chrono::high_resolution_clock::now();

  explicit ControlGeneratorBase(const ros::NodeHandle& nh,
                                std::string robot_ip,
                                double dynamic_rel,
                                std::array<double, 3> customized_gravity_direction,
                                bool is_customized_install,
                                std::array<std::string, 7> joint_names)
      : MotionGeneratorBase(std::move(robot_ip), dynamic_rel), JointLimitTorqueRegulator(nh, std::move(joint_names)) {
    joint_tau_cmd_ = std::make_shared<std::array<double, 7>>();

    is_customized_install_ = std::make_shared<bool>(is_customized_install);
    customized_gravity_direction_ = std::make_shared<std::array<double, 3>>(customized_gravity_direction);

  }

  bool control() override {
    try {
      std::cout << " Franka torque control start. " << std::endl;
      robot_->control([this](const franka::RobotState& robot_state, franka::Duration period) -> franka::Torques {
        if (!is_controlling_) {
          robot_->stop();
        throw franka::ControlException("Control loop stopped.");
      }
        // std::cout << "  interval " << (std::chrono::high_resolution_clock::now() - last_time).count() / 1000000.0 << std::endl;
        // last_time = std::chrono::high_resolution_clock::now();
        return this->controlCallback(robot_state, period);
      }, true, 500.0);
    } catch (const franka::Exception& e) {
      is_controlling_ = false;
      is_reading_ = false;
      robot_->stop();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
      std::cout <<"Control loop stopped." <<std::endl;
      // logWarningList<std::array<double, 7>>(*joint_tau_cmd_, std::string("Torque command caused error %s", e.what()));
      return false;
    }
    return true;
  }

 protected:
  // If the robot is installed other than the default pose
  std::shared_ptr<bool> is_customized_install_;
  std::shared_ptr<std::array<double, 3>> customized_gravity_direction_;
  Eigen::VectorXd torque_cmd; // motion or interaction torque
  std::shared_ptr<std::array<double, 7>> joint_tau_cmd_; // with gravity compensation

  virtual franka::Torques controlCallback(const franka::RobotState& robot_state, franka::Duration period) = 0;

  virtual void getTorques(const franka::RobotState& robot_state) = 0;

  /**
   * Get the gravity compensation torques for the joints. If the robot is not installed in the canonical pose,
   * the compensation torques equal to that caused by a customized pose minus that caused by a canonical install.
   * Otherwise, the compensation is all zeros (the gravity will be canceled by Franka's internal compensation).
   * @param robot_state Current state of the robot.
   * @retval gravity_compensation Gravity compensation torques for the joints.
   */
  void getGravityCompensation(const franka::RobotState& robot_state, Eigen::VectorXd& gravity_compensation) {
    if (*is_customized_install_) {
      std::array<double, 7> normal_gravity = model_->gravity(robot_state);
      std::array<double, 7> customized_gravity = model_->gravity(robot_state, *customized_gravity_direction_);
      Eigen::Map<const Eigen::Matrix<double, 7, 1>> ng(normal_gravity.data());
      Eigen::Map<const Eigen::Matrix<double, 7, 1>> cg(customized_gravity.data());
      gravity_compensation = cg - ng;
    } else {
      gravity_compensation.setZero();
    }
  }
};


/**
 * JointTorquesGenerator
 * A smoothed torques generator based on Cartesian impedance inherited from the control generator base.
 */
class JointTorquesGenerator : public ControlGeneratorBase {

private:
  double control_rate_;
  double loop_time_;
  // std::mutex position_metux;
  // std::mutex velcity_metux;
  // std::mutex torque_metux;
 public:


  explicit JointTorquesGenerator(const ros::NodeHandle& nh,
                                              std::string robot_ip,
                                              double control_rate,
                                              double dynamic_rel,
                                              std::array<double, 3> customized_gravity_direction,
                                              bool is_customized_install,
                                              std::array<std::string, 7> joint_names)
      : ControlGeneratorBase(nh,
                             std::move(robot_ip),
                             dynamic_rel,
                             customized_gravity_direction,
                             is_customized_install,
                             std::move(joint_names)),
  control_rate_(control_rate) {
    loop_time_ = 1.0 / control_rate_;
    torque_cmd.resize(7);
  }

  void start_read_loop()
  {
    is_reading_ = true;
    std::thread t1(&JointTorquesGenerator::read_loop, this);
    t1.detach();
    //  t1.join();
  }

  void start_control_loop()
  {
    if(is_reading_) {
      is_reading_ = false;
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
    is_controlling_ = true;
    std::thread t1(&JointTorquesGenerator::ctrl_loop, this);
    t1.detach();
    //  t1.join();
  }

  void read_loop() {
    while (ros::ok()  && is_reading_ && !ros::isShuttingDown()) {
      franka::RobotState robot_state_temp = robot_->readOnce();
      state_locker.lock();
      *robot_state_ = robot_state_temp;
      state_locker.unlock();
    }
  }

  void ctrl_loop() {
    control();
  }

  void stop() {
    is_controlling_ = false;
    is_reading_ = false;
    // robot_->stop();
    // std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  Eigen::Matrix<double,7,1> get_joint_position(){
    state_locker.lock();
    Eigen::Matrix<double, 7, 1> ret(robot_state_->q.data());
    // Eigen::Matrix<double, 7, 1> ret2(robot_state_->theta.data());
    // std::cout <<  "robot_state_->q.data() " << ret.transpose() <<std::endl;
    // std::cout <<  "robot_state_->theta.data()" << ret2.transpose() <<std::endl;
    state_locker.unlock();
    return ret;
  }

  Eigen::Matrix<double,7,1> get_joint_velocity(){
    state_locker.lock();
    Eigen::Matrix<double, 7, 1> ret(robot_state_->dq.data());
    state_locker.unlock();
    return ret;
  }

  Eigen::Matrix<double,7,1> get_joint_torque(){
    state_locker.lock();
    franka::RobotState  robot_state = *robot_state_;
    state_locker.unlock();
    Eigen::VectorXd gravity_compensation;
    getGravityCompensation(robot_state, gravity_compensation);
    Eigen::Matrix<double, 7, 1> ret(robot_state.tau_ext_hat_filtered.data());
    return -(ret - gravity_compensation);
  }

  bool loadCurrentTorqueCommand(std::vector<double>& torque_cmd_) {

    if(torque_cmd_.size() < 7) {
      ROS_ERROR_STREAM("torque_cmd size " << torque_cmd_.size() << " less than joint size");
      return false;
    }else if(torque_cmd_.size() > 7){
      ROS_ERROR_STREAM("torque_cmd size " << torque_cmd_.size() << " more than joint size");
      return false;
    }

    for (long i = 0; i < 7; ++i) {
      torque_cmd[i] = torque_cmd_[i];
    }

    return true;
  }

  bool loadCurrentTorqueCommand(Eigen::Matrix<double,7,1>& torque_cmd_) {
    torque_cmd = torque_cmd_;
    return true;
  }

  bool waitUntilFinished() override { return false; }

 protected:
  std::shared_ptr<Eigen::Matrix<double, 6, 6>> cartesian_stiffness_;
  std::shared_ptr<Eigen::Matrix<double, 6, 6>> cartesian_damping_;


  franka::Torques controlCallback(const franka::RobotState& robot_state, franka::Duration period) override {
    state_locker.lock();
      *robot_state_ = robot_state;
    state_locker.unlock();
      *elapsed_time_ += period.toSec();

      // We should get the torques before returning the joint_tau_cmd_ because it is not initialized and the robot_state
      // may change after the initialization.
      getTorques(robot_state);

      return *joint_tau_cmd_;
  }

  void getTorques(const franka::RobotState& robot_state) override {
    Eigen::VectorXd gravity_compensation(7);
    getGravityCompensation(robot_state, gravity_compensation);
    // static size_t print_counter = 0; // 定义一个静态变量作为计数器
    // print_counter++; // 每次调用函数时递增计数器
    std::array<double, 7> coriolis_array = model_->coriolis(robot_state);
    std::array<double, 42> jacobian_array = model_->zeroJacobian(franka::Frame::kEndEffector, robot_state);

    Eigen::Map<const Eigen::Matrix<double, 7, 1>> coriolis(coriolis_array.data());
    Eigen::Map<const Eigen::Matrix<double, 6, 7>> jacobian(jacobian_array.data());
    Eigen::Map<const Eigen::Matrix<double, 7, 1>> q(robot_state.q.data());
    Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(robot_state.dq.data());

    Eigen::VectorXd tau_regulated(7), tau_d(7), tau_nullspace_task(7), tau_task(7);

    // !!!
    // std::cout << "!!!!!!!!!!!!!!torque_cmd  " << torque_cmd.transpose() <<std::endl;
    // torque_cmd.setZero();
    // tau_regulated.setZero();
    // regulate(robot_state, torque_cmd, tau_regulated);
    tau_d << torque_cmd + coriolis + gravity_compensation;

    for (long i = 0; i < 7; ++i) {
      joint_tau_cmd_->at(i) = tau_d[i];
    }
  }
};


}  // namespace curi

#endif  // FRANKA_DRIVER_H
