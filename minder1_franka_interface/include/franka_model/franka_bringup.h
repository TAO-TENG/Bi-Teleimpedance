#ifndef FRANKA_BRINGUP_H
#define FRANKA_BRINGUP_H
#include <pinocchio/fwd.hpp>
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/algorithm/joint-configuration.hpp"
#include "pinocchio/algorithm/kinematics.hpp"
#include "pinocchio/algorithm/jacobian.hpp"
#include "pinocchio/algorithm/frames.hpp"
#include "pinocchio/algorithm/rnea.hpp"
#include "pinocchio/algorithm/crba.hpp"
#include "pinocchio/algorithm/aba.hpp"
#include "pinocchio/algorithm/compute-all-terms.hpp"
// realtime tools
#include <realtime_tools/realtime_buffer.h>
#include <robot_kit/robot_dynamics.h>
#include <robot_kit/robot_jacobian.h>
#include <robot_kit/robot_kinematics.h>

#include <chrono>
#include <robot_kit/robot_state.h>
#include <robot_kit/robot_tool.h>
#include <robot_kit/robot_model.h>
#include <robot_kit/robot_dynamics.h>
#include <robot_kit/intent_force.h>
#include <robot_kit/robot_joint_limit.h>
#include <robot_kit/robot_null_space_controller.h>
#include <robot_kit/robot_safe.h>
// #include "franka_model/franka_driver.h"

#include <franka/model.h>
#include <franka/robot.h>

// # define TORQUE_FILTER_A {1.0,\
// -3.878471923911572361021171673201024532318115234375,\
// 5.65107832818536959251787266111932694911956787109375,\
// -3.665872923070538025314135666121728718280792236328125,\
// 0.8932948066951025278825682107708416879177093505859375}
//
// # define TORQUE_FILTER_B {0.000001669093632216010996059088640486312016264491830952465534210205078125, \
// 0.0000066763745288640439842363545619452480650579673238098621368408203125,\
// 0.00001001456179329606639987100547006804163174820132553577423095703125, \
// 0.0000066763745288640439842363545619452480650579673238098621368408203125,\
// 0.000001669093632216010996059088640486312016264491830952465534210205078125}

class Franka_Base: public Robot_State<7>{
public:
  std::string name;
  double Hzc;
  std::string robot_ip;
  std::array<std::string, 7> joint_names_;
  bool is_customized_install{true};
  std::array<double, 3> gravity_direction{};
  std::shared_ptr<double> elapsed_time;

  std::atomic<bool> stopFlag;

  pinocchio::FrameIndex tcpFrameId;
  pinocchio::FrameIndex flangeFrameId;

  Filiter<7> forceFiliter;
  Filiter<7> velFiliter;
  int mode;

  void loadParam(rclcpp::Node& nh, const std::string& param_name, Eigen::Matrix<double,7,1>& array, size_t size);
  double loadParam(rclcpp::Node& nh, const std::string& param_name);

  Eigen::Matrix<double,7,1>  _joint_position_no_filiter;
  Eigen::Matrix<double,7,1>  _joint_velocity_no_filiter;
  Eigen::Matrix<double,7,1>  _joint_torque_no_filiter;
  Eigen::Matrix<double,7,1>  _joint_position_prev;
  Eigen::Matrix<double,7,1>  _joint_velocity_prev;
  Eigen::Matrix<double,7,1>  _joint_torque_prev;
  Eigen::Matrix<double,7,1>  _joint_position_filited;
  Eigen::Matrix<double,7,1>  _joint_velocity_filited;
  Eigen::Matrix<double,7,1>  _joint_torque_filited;

  // curi::JointTorquesGenerator interface;

//  FRI_Driver fri;
  Pinocchio_Model pino;
  Jacobian<7,6> Jtcp, Jflange;
  Joint_Dynamics<7> JD;
  Cartesian_Dynamics<6> CD;
  Cartesian_Dynamics<6> CD_flange;
  Redundant_Dynamics<7,6> RD;

  Joint_Limit<7> JL;
  Null_Space_Controller NSC;
  Cartesian_Safe CF;
  Torque_Safe<7> TF;
  Velocity_Safe<7> VF;

  bool stateReadFlag;
  Eigen::Matrix<double,7,1> nullTorqueCommand;
  Eigen::Matrix<double,7,1> nullTorqueCommand_prev;

  Eigen::Matrix<double,7,1> dq_JJ;

  Franka_Base(rclcpp::Node& nh, std::string name_, std::string frankaUrdfDir, std::string robot_ip_, double Hzc_, franka::RobotState& current_state_);


  virtual ~Franka_Base();

  virtual void updateState(franka::RobotState& current_state_);

  virtual Eigen::Matrix<double,7,1> computeNullTorque();

  void transDesired();

  void transCommond();

  void jointcCommondTorque();

  void setTool();

  virtual Eigen::Matrix<double,7,1>   getCommand();

  virtual void startControlLoop();

  virtual void stop();

  virtual void outoflineVirtualMethod();
};


class Franka : public Franka_Base{

public:
  // curi::JointTorquesGenerator interface;

  Eigen::Matrix<double,7,1> last_torque;
  Eigen::Matrix<double,7,1> last_torque_filitered;

  int same_torque_command_num;

  Franka(rclcpp::Node& nh, std::string name_, std::string frankaUrdfDir, std::string robot_ip_, double Hzc_, franka::RobotState& current_state_);

  void updateState(franka::RobotState& current_state_) override;

  Eigen::Matrix<double,7,1>  computeNullTorque() override;

  void transDesired();

  void transCommond();

  void jointcCommondTorque();

  void setTool();

  Eigen::Matrix<double,7,1> getCommand() override;

  void startControlLoop() override;

  void stop() override;

};


class Franka_Simulation: public Franka_Base{

public:

  Franka_Simulation(rclcpp::Node& nh, std::string name_, std::string frankaUrdfDir, std::string robot_ip_, double Hzc_, franka::RobotState& current_state_);

  void updateState(State_Joint<7> joints_state);
};


#endif // FRANKA_BRINGUP_H
