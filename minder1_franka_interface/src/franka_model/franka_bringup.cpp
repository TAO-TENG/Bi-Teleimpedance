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
// #include <realtime_tools/realtime_buffer.h>
#include <robot_kit/robot_dynamics.h>
#include <robot_kit/robot_jacobian.h>
#include <robot_kit/robot_kinematics.h>
//#include <robot_kit/common_tools.h>

#include <chrono>
#include <robot_kit/robot_state.h>
#include <robot_kit/robot_tool.h>
#include <robot_kit/robot_model.h>
#include <robot_kit/intent_force.h>
#include <robot_kit/robot_joint_limit.h>
#include <robot_kit/robot_null_space_controller.h>
#include <control_toolbox/filters.hpp>
// #include <frankx/frankx.hpp>
// #include <frankx/motion_generator.hpp>
#include <franka_model/franka_bringup.h>
// #include <franka_model/franka_driver.h>
#include <franka/model.h>
#include <franka/robot.h>

Franka_Base::Franka_Base(rclcpp::Node& nh, std::string name_, std::string frankaUrdfDir, std::string robot_ip_, double Hzc_, franka::RobotState& current_state_):
name(name_), robot_ip(robot_ip_), pino(frankaUrdfDir), Hzc(Hzc_), NSC(Hzc_){
  stopFlag = false;
  mode = 0;
   // find pinocchio frame
  auto it = std::find_if(pino.model.frames.begin(), pino.model.frames.end(), [](const pinocchio::Frame& frame) {
      return frame.name.find("end_effector_fixed_joint") != std::string::npos; // 查找子字符串
  });

  if (it != pino.model.frames.end()) {
      int index = std::distance(pino.model.frames.begin(), it); // 获取索引
      std::cout << "Found frame at index " << index << ": " << it->name << std::endl;
    tcpFrameId = index;
  } else {
      std::cout << "No frame with 'end_effector_fixed_joint' found." << std::endl;
      exit(-1);
  }

  it = std::find_if(pino.model.frames.begin(), pino.model.frames.end(), [](const pinocchio::Frame& frame) {
      return frame.name.find("flange_joint") != std::string::npos; // 查找子字符串
  });

  if (it != pino.model.frames.end()) {
    int index = std::distance(pino.model.frames.begin(), it); // 获取索引
    std::cout << "Found frame at index " << index << ": " << it->name << std::endl;
    flangeFrameId = index;
  } else {
    std::cout << "No frame with 'flange_joint' found." << std::endl;
    exit(-1);
  }

  activeMoudle(Robot_Module::joint,{all},{0});
  activeMoudle(Robot_Module::nullSpace,{all},{0});
  activeMoudle(Robot_Module::flange,{all},{0});
  activeMoudle(Robot_Module::tcp,{all},{0});
  activeMoudle(Robot_Module::tool,{all},{0});


  // pinocchio::InertiaTpl<double,0> toolInertia = pino.model.frames[tcpFrameId].inertia;
  //    pinocchio::InertiaTpl<double,0> toolInertia = pino.model.inertias[toolInertiaId];
  // Tool_Args urdfTool("urdfTool");
  //
  // urdfTool.mass = toolInertia.mass();
  // urdfTool.barycenter = toolInertia.lever();
  // urdfTool.inertia = toolInertia.inertia();
  // urdfTool.gravity << 0, 0, -9.8;
  //
  // // tool tcp & tgc
  // Pose T_tb_tcp(pino.model.frames[tcpFrameId].placement.rotation(),pino.model.frames[tcpFrameId].placement.translation());
  // urdfTool.addTCP("urdfTCP", T_tb_tcp.T());
  // tool->addTool(urdfTool);
  // tool->switchTool(urdfTool.name);

  // addtcp("urdfTCP", {all}, {0});
  // tcp = std::shared_ptr<State_Stream<State_Cartesian>>(&(tcps->find("urdfTCP")->second));

  //    NSC.min_null_angle = -30 * M_PI/180.0;
  //    NSC.max_null_angle = 30 * M_PI/180.0;
  NSC.min_null_angle = -60 * M_PI / 180.0;
  NSC.max_null_angle = -30 * M_PI / 180.0;
  NSC.max_velocity = 40 * M_PI / 180.0;
  NSC.pose_imp_var_range = 10 * M_PI / 180.0;

  loadParam(nh, "K_POSITION", JL.JLP.k_position, 7);
  loadParam(nh, "K_VELOCITY", JL.JLP.k_velocity, 7);
  loadParam(nh, "K_TORQUE", JL.JLP.k_torque, 7);
  loadParam(nh, "SAFETY_PERCENTAGE", JL.JLP.safety_percentage, 7);
  loadParam(nh, "joint_max_limit", JL.JLP.max_position, 7);
  loadParam(nh, "joint_min_limit", JL.JLP.min_position, 7);
  loadParam(nh, "max_velocity", JL.JLP.velocity, 7);
  loadParam(nh, "max_effort", JL.JLP.torque, 7);

  JL.has_velocity_limits = true;
  JL.has_position_limits = true;
  JL.has_torque_limits = true;

  CF.setMinT(loadParam(nh,"MIN_X"),loadParam(nh,"MIN_Y"),loadParam(nh,"MIN_Z"));
  CF.setMaxT(loadParam(nh,"MAX_X"),loadParam(nh,"MAX_Y"),loadParam(nh,"MAX_Z"));
  CF.TransSafeOn = true;
  CF.setMaxActiveNum(10);

  loadParam(nh, "TORQUE_MAX", TF.Tmax , 7);
  loadParam(nh, "DIFF_TORQUE_MAX", TF.dTmax , 7);
  TF.TmaxOn = true;
  TF.dTmaxOn = true;
  TF.maxmax_multiple.fill(1.0);
  TF.maxmax_multiple.tail(3).fill(3.0);
  TF.setMaxActiveNum(10);

  loadParam(nh, "VELOCITY_MAX", VF.maxJoinVel , 7);
  // VF.maxJoinVel << VELOCITY_MAX_1, VELOCITY_MAX_2, VELOCITY_MAX_3, VELOCITY_MAX_4, VELOCITY_MAX_5, VELOCITY_MAX_6, VELOCITY_MAX_7;
  VF.setMaxTransVel(loadParam(nh,"CARTESIAN_TRANSLATION_MAX_VELOCITY"));
  VF.setMaxRotVel(loadParam(nh,"CARTESIAN_ROTATION_MAX_VELOCITY"));
  VF.TransSafeOn = true;
  VF.RotSafeOn = true;
  VF.setMaxActiveNum(10);

  nullTorqueCommand.setZero();
  nullTorqueCommand_prev.setZero();
  // velFiliter.set(TORQUE_FILTER_A, TORQUE_FILTER_B);
  // forceFiliter.set(TORQUE_FILTER_A, TORQUE_FILTER_B);

}

void Franka_Base::loadParam(rclcpp::Node& nh, const std::string& param_name, Eigen::Matrix<double,7,1>& array, size_t size) {
  // 声明参数（如果尚未声明）
  if (!nh.has_parameter(param_name)) {
    nh.declare_parameter(param_name, std::vector<double>{});
  }

  std::vector<double> param_array;

  try {
    param_array = nh.get_parameter(param_name).as_double_array();
  } catch (const rclcpp::exceptions::ParameterNotDeclaredException& e) {
    RCLCPP_WARN(nh.get_logger(), "Failed to get parameter: %s", param_name.c_str());
    exit(-1);
  } catch (const rclcpp::ParameterTypeException& e) {
    RCLCPP_ERROR(nh.get_logger(), "Parameter %s is not a double array", param_name.c_str());
    exit(-1);
  }

  if (param_array.size() != size) {
    RCLCPP_ERROR(nh.get_logger(), "Parameter %s is not an array with size %zu (actual size: %zu)",
              param_name.c_str(), size, param_array.size());
    exit(-1);
  }

  for (size_t i = 0; i < param_array.size(); ++i) {
    array[i] = param_array[i];
  }
}

double Franka_Base::loadParam(rclcpp::Node& nh, const std::string& param_name) {
  // 声明参数（如果尚未声明）
  if (!nh.has_parameter(param_name)) {
    nh.declare_parameter(param_name, 0.0);
  }

  double param_value;

  try {
    param_value = nh.get_parameter(param_name).as_double();
  } catch (const rclcpp::exceptions::ParameterNotDeclaredException& e) {
    RCLCPP_WARN(nh.get_logger(), "Failed to get parameter: %s", param_name.c_str());
    throw std::runtime_error("Failed to get parameter: " + param_name);
  } catch (const rclcpp::ParameterTypeException& e) {
    RCLCPP_WARN(nh.get_logger(), "Parameter %s is not a double", param_name.c_str());
    throw std::runtime_error("Failed to get parameter: " + param_name);
  }

  return param_value;
}

void Franka_Base::updateState(franka::RobotState& current_state_) {}

Eigen::Matrix<double,7,1>  Franka_Base::computeNullTorque(){}

void Franka_Base::transDesired(){}

void Franka_Base::transCommond(){}

void Franka_Base::jointcCommondTorque(){}

void Franka_Base::setTool(){}

Eigen::Matrix<double,7,1>  Franka_Base::getCommand(){    std::cout << "Franka_Base::writeCommand()" <<std::endl;
}

void Franka_Base::startControlLoop(){}

void Franka_Base::stop(){
  stopFlag = true;
  std::cout << "Franka_Base stop invalid.";}

Franka_Base::~Franka_Base(){
}

void Franka_Base::outoflineVirtualMethod(){}

Franka::Franka(rclcpp::Node& nh, std::string name_, std::string frankaUrdfDir,
    std::string robot_ip_, double Hzc_, franka::RobotState& current_state_)
    : Franka_Base(nh, name_, frankaUrdfDir, robot_ip_, Hzc_, current_state_){
  // interface.start_read_loop();

  _joint_position_no_filiter = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(current_state_.q.data());
  _joint_velocity_no_filiter = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(current_state_.dq.data());
  _joint_torque_no_filiter = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(current_state_.tau_ext_hat_filtered.data());

  _joint_position_prev = _joint_position_no_filiter;
  _joint_velocity_prev = _joint_velocity_no_filiter;
  _joint_torque_prev = _joint_torque_no_filiter;

  _joint_position_filited = _joint_position_no_filiter;
  _joint_velocity_filited = _joint_velocity_no_filiter;
  _joint_torque_filited = _joint_torque_no_filiter;

  last_torque.setZero();
  last_torque_filitered.setZero();

  std::cout << " Franka init finisehed. " <<std::endl;
}


void Franka::updateState(franka::RobotState& current_state_) {

  _joint_position_prev = _joint_position_filited;
  _joint_velocity_prev = _joint_velocity_filited;
  _joint_torque_prev = _joint_torque_filited;

  _joint_position_no_filiter = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(current_state_.q.data());
  _joint_velocity_no_filiter = Eigen::Map<const Eigen::Matrix<double, 7, 1>>(current_state_.dq.data());
  _joint_torque_no_filiter = - Eigen::Map<const Eigen::Matrix<double, 7, 1>>(current_state_.tau_ext_hat_filtered.data());

  // if(_joint_position_prev.norm() > 1e-9 ) {
  //   _joint_velocity_no_filiter = (_joint_position_no_filiter - _joint_position_prev) * Hzc;
  //
  // }else {
  //   _joint_velocity_no_filiter.fill(0);
  // }
  //

  // 1000 hz
  for (int i = 0; i < 7; i++) {
    _joint_position_filited[i] = filters::exponentialSmoothing(_joint_position_no_filiter[i], _joint_position_prev[i], 0.2);
  }

  for (int i = 0; i < 7; i++) {
    _joint_velocity_filited[i] = filters::exponentialSmoothing(_joint_velocity_no_filiter[i], _joint_velocity_prev[i], 0.15);
  }

  for (int i = 0; i < 7; i++) {
    _joint_torque_filited[i] = filters::exponentialSmoothing(_joint_torque_no_filiter[i], _joint_torque_prev[i], 0.012);
  }


  // // MPIC
  // for (int i = 0; i < 7; i++) {
  //   _joint_position_filited[i] = filters::exponentialSmoothing(_joint_position_no_filiter[i], _joint_position_prev[i], 0.15);
  // }
  //
  // for (int i = 0; i < 7; i++) {
  //   _joint_velocity_filited[i] = filters::exponentialSmoothing(_joint_velocity_no_filiter[i], _joint_velocity_prev[i], 0.1);
  // }

  // joint->actual->position = _joint_position_no_filiter;
  joint->actual->position = _joint_position_filited;
  // joint->actual->vel = _joint_velocity_no_filiter;
  joint->actual->vel = _joint_velocity_filited;
  // joint->actual->force = _joint_torque_no_filiter;
  joint->actual->force = _joint_torque_filited;


  //
  // for (int i = 0; i < 7; i++) {
  //   _joint_torque_filited[i] = filters::exponentialSmoothing(_joint_torque_no_filiter[i], _joint_torque_prev[i], 0.04);
  // }


  // _joint_velocity_filited = velFiliter.compute(_joint_velocity_no_filiter);
  // _joint_torque_filited = forceFiliter.compute(_joint_torque_no_filiter);

  // joint->actual->vel = _joint_velocity_filited;
  // joint->actual->force = _joint_torque_filited;

  forwardKinematics(pino.model, pino.data, joint->actual->position);

  framesForwardKinematics(pino.model, pino.data, joint->actual->position);

  computeJointJacobians(pino.model,pino.data, joint->actual->position);

  pinocchio::computeJointJacobiansTimeVariation(pino.model, pino.data, joint->actual->position, joint->actual->vel);

  tcp->actual->position.trans() = pino.data.oMf[tcpFrameId].translation();
  tcp->actual->position.rot() = pino.data.oMf[tcpFrameId].rotation();

  flange->actual->position.trans() = pino.data.oMf[flangeFrameId].translation();
  flange->actual->position.rot() = pino.data.oMf[flangeFrameId].rotation();

  updateFramePlacements(pino.model, pino.data);

  // tcp's Jacobian & dJ_dt & velovity
  Eigen::Matrix<double,6,7> Jtemp;
  Eigen::Matrix<double,6,7> dJtemp;
  Jtemp.fill(0);
  pinocchio::getFrameJacobian(pino.model, pino.data, tcpFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jtemp);
  Jtcp.setJ(Jtemp);
//  Jtcp.activeUpdateJMark();

  dJtemp.fill(0);
  pinocchio::getFrameJacobianTimeVariation(pino.model, pino.data, tcpFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, dJtemp);
  Jtcp.setdJ(dJtemp);

  tcp->actual->vel = Jtcp.J() * joint->actual->vel;

  // flange's Jacobian & dJ_dt & velovity & force
  Jtemp.fill(0);
  pinocchio::getFrameJacobian(pino.model, pino.data, flangeFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jtemp);
  Jflange.setJ(Jtemp);

  dJtemp.fill(0);
  pinocchio::getFrameJacobianTimeVariation(pino.model, pino.data, flangeFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, dJtemp);
  Jflange.setdJ(dJtemp);

  flange->actual->vel = Jflange.J() * joint->actual->vel;

  // frame force
  tcp->actual->force = CD.forceProjection<7>((joint->actual->force), Jtcp);
  flange->actual->force = CD.forceProjection<7>((joint->actual->force), Jflange);

  pinocchio::crba(pino.model, pino.data, joint->actual->position);

  JD.M = pino.data.M;
  for(int i = 0; i < JD.nJoints ;i++)
  {
    for(int j = 0; j < i;j++)
    {
      JD.M(i,j) = JD.M(j,i);
    }
  }

  CD.lambdaProjection<7>(JD.M, Jtcp);
  CD.computeH<7>(Jtcp);

  CD_flange.lambdaProjection<7>(JD.M, Jflange);
  CD_flange.computeH<7>(Jflange);
}

Eigen::Matrix<double,7,1> Franka::computeNullTorque(){

  //dJ
  double epsilon = 0.001;
  Eigen::Matrix<double,7,1> dJ;
  Eigen::Matrix<double,6,7> Jacobian2;
  for (int i=0;i<7;++i) {
    dJ.fill(0);
    dJ[i] = epsilon;
    pinocchio::computeFrameJacobian(pino.model, pino.data, joint->actual->position + dJ, tcpFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jacobian2);
    Jtcp.dJ_dqi(i) = (Jacobian2 - Jtcp.J()) / epsilon;
  }

            Eigen::Matrix<double,7,1> dJJT;
            for (int j = 0; j < 7; ++j){
                dJJT[j] = (Jtcp.dJ_dqi(j) * Jtcp.J().transpose() + Jtcp.J() * Jtcp.dJ_dqi(j).transpose()).diagonal().sum();
            }

            Eigen::Matrix<double,7,1> dJJT_max;
            dJJT_max.fill(2.0);

            Eigen::Matrix<double,7,1> dq_max;
            dq_max.fill(4.8);

            // dq_max << 1.2, 1.2, 1.2, 1.2, 1.2, 1.2, 1.2;

            for (int j = 0; j < 7; ++j){
                if (dJJT[j] > dJJT_max[j]) dq_JJ[j] = dq_max[j];
                else if(dJJT[j] < -dJJT_max[j]) dq_JJ[j] = -dq_max[j];
                else dq_JJ[j] = dq_max[j] * (dJJT[j] / dJJT_max[j]);
            }

            Eigen::Matrix<double,7,1> toruqe_JJ, toruqe_JJ_null;
            Eigen::Matrix<double,7,1> Kd;

            Kd << 6, 15, 10, 10, 10, 5, 5;
            // Kd = Kd * 0.75;
            toruqe_JJ = Kd.cwiseProduct(dq_JJ);
            Jtcp.setW(Eigen::MatrixXd::Identity(7, 7));
            toruqe_JJ_null = Jtcp.NP() * toruqe_JJ;

  // Eigen::Matrix<double,7,1> decay_factor;
  // decay_factor << 1,1,1,1,0.5,0.2,0.1;
  // toruqe_JJ_null = toruqe_JJ_null.cwiseProduct(decay_factor);

  // std::cout << "################ "  << std::endl;
  // std::cout << "dJJT " << dJJT.transpose() << std::endl;
  // std::cout << "dq_JJ " << dq_JJ.transpose() << std::endl;
  // std::cout << "toruqe_JJ " << toruqe_JJ.transpose() << std::endl;
  // std::cout << "toruqe_JJ_null " << toruqe_JJ_null.transpose() << std::endl;

            Eigen::Matrix<double,7,1> toruqe_max_null, dtorque_max_null;
            toruqe_max_null << 20, 20, 20, 15, 8, 5, 5;
            dtorque_max_null << 500, 500, 500, 500, 500, 500, 500;

            Eigen::Matrix<double,7,1> toruqe_null_limited;
            toruqe_null_limited.setZero();
            for (int j = 0; j < 7; ++j){

                if (toruqe_JJ_null[j] > toruqe_max_null[j])  toruqe_null_limited[j] = toruqe_max_null[j];
                else if (toruqe_JJ_null[j] < -toruqe_max_null[j])  toruqe_null_limited[j] = -toruqe_max_null[j];
                else toruqe_null_limited[j] = toruqe_JJ_null[j];

              // std::cout << "nullTorqueCommand_prev[j]  " << nullTorqueCommand_prev[j]  << std::endl;
              //   std::cout << "toruqe_null_limited " << toruqe_null_limited.transpose() << std::endl;
              // std::cout << "dtorque_max_null[j] / Hzc " << dtorque_max_null[j] / Hzc << std::endl;
              //   std::cout << "dtorque_max_null[j]  " << dtorque_max_null[j]  << std::endl;

                if (toruqe_null_limited[j] - nullTorqueCommand_prev[j] > dtorque_max_null[j] / Hzc)  toruqe_null_limited[j] = nullTorqueCommand_prev[j] + dtorque_max_null[j] / Hzc;
                else if (toruqe_null_limited[j] - nullTorqueCommand_prev[j] < - dtorque_max_null[j] / Hzc)  toruqe_null_limited[j] = nullTorqueCommand_prev[j] - dtorque_max_null[j] / Hzc;
            }

  // std::cout << "joint->actual->position " << joint->actual->position.transpose() << std::endl;
  // std::cout << "joint->actual->vel " << joint->actual->vel.transpose() << std::endl;
  // std::cout << "toruqe_JJ " << toruqe_JJ.transpose() << std::endl;
  // std::cout << "toruqe_JJ_null " << toruqe_JJ_null.transpose() << std::endl;
  // std::cout << "toruqe_null_limited " << toruqe_null_limited.transpose() << std::endl;

  nullTorqueCommand = toruqe_null_limited;
  nullTorqueCommand_prev = toruqe_null_limited;
  return toruqe_null_limited;
}

void setTool(double mass){

}

void Franka::transDesired(){

}

void Franka::transCommond(){

}

void Franka::jointcCommondTorque(){

}

Eigen::Matrix<double,7,1> Franka::getCommand(){

  bool safeStopFlag = false;

  // torque safe limit
  // safeStopFlag = safeStopFlag | TF.active(joint->commond->force, 1.0/Hzc);

    // position limit
    safeStopFlag = safeStopFlag | CF.active(flange->actual->position);

    // torque safe limit
    safeStopFlag = safeStopFlag | TF.active(joint->commond->force, 1.0/Hzc);

    // cartrsian  and joint  velocity safe limit
    safeStopFlag = safeStopFlag | VF.activeTrans(flange->actual->vel);

    safeStopFlag = safeStopFlag | VF.activeJoint(joint->actual->vel);

   // joint position limit
    // joint->commond->force = JL.enforceLimits(joint->commond->force, joint->actual->position, joint->actual->vel, 1.0/Hzc);

  if(!safeStopFlag) {
    if((last_torque - joint->commond->force).norm() < 1e-6 && joint->commond->force.norm() > 1e-3) {
      same_torque_command_num +=1;
    }else {
      same_torque_command_num = 0;
    }

    if(same_torque_command_num > 100 && !stopFlag) {
      std::cout << "!!!!!!!!! same_torque_command_num number more than 100 !!!!!!!!!" << std::endl;
      std::cout << " joint->actual->position  " << joint->actual->position.transpose() << std::endl;
      std::cout << " tcp->actual->force  " << tcp->actual->force.transpose() << std::endl;
      std::cout << " joint->actual->force  " << joint->actual->force.transpose() << std::endl;
      std::cout << " joint->commond->force  " << joint->commond->force.transpose() << std::endl;
      std::cout << " last_torque  " << last_torque.transpose() << std::endl;

      Eigen::Matrix<double,7,1> zeroTorque;
      zeroTorque.setZero();

      stop();
      return zeroTorque;
    }

    // for (int i = 0; i < 7; i++) {
    //   last_torque_filitered[i] = filters::exponentialSmoothing(joint->commond->force[i], last_torque_filitered[i], 0.15);
    // }

    // interface.loadCurrentTorqueCommand(joint->commond->force);
    // interface.loadCurrentTorqueCommand(last_torque_filitered);
    last_torque = joint->commond->force;
    return joint->commond->force;
  } else {
    stop();
    Eigen::Matrix<double,7,1> zeroTorque;
    zeroTorque.setZero();

    return zeroTorque;
  }

}

void Franka::startControlLoop() {
  // !!!!!!!!!!!!!!!!!!!! interface to do
  // interface.start_control_loop();
}

void Franka::stop() {
  // !!!!!!!!!!!!!!!!!!!! interface to do
  // interface.stop();
  stopFlag = true;
}


Franka_Simulation::Franka_Simulation(rclcpp::Node& nh, std::string name_,
    std::string frankaUrdfDir, std::string robot_ip_, double Hzc_, franka::RobotState& current_state_)
    : Franka_Base(nh, name_, frankaUrdfDir, robot_ip_, Hzc_, current_state_)
{}

void Franka_Simulation::updateState(State_Joint<7> joints_state) {
  _joint_position_prev = joint->actual->position;
  _joint_velocity_prev = _joint_velocity_filited;
  _joint_torque_prev = _joint_torque_filited;

  *joint->actual = joints_state;

  // for (int i = 0; i < 7; i++) {
  //   _joint_velocity_filited[i] = filters::exponentialSmoothing(_joint_velocity_no_filiter[i], _joint_velocity_prev[i], 0.04);
  // }
  //
  // for (int i = 0; i < 7; i++) {
  //   _joint_torque_filited[i] = filters::exponentialSmoothing(_joint_torque_no_filiter[i], _joint_torque_prev[i], 0.04);
  // }

  // _joint_velocity_filited = velFiliter.compute(_joint_velocity_no_filiter);
  // _joint_torque_filited = forceFiliter.compute(_joint_torque_no_filiter);

  // joint->actual->vel = _joint_velocity_filited;
  // joint->actual->force = _joint_torque_filited;

  forwardKinematics(pino.model, pino.data, joint->actual->position);

  framesForwardKinematics(pino.model, pino.data, joint->actual->position);

  computeJointJacobians(pino.model,pino.data, joint->actual->position);

  pinocchio::computeJointJacobiansTimeVariation(pino.model, pino.data, joint->actual->position, joint->actual->vel);

  tcp->actual->position.trans() = pino.data.oMf[tcpFrameId].translation();
  tcp->actual->position.rot() = pino.data.oMf[tcpFrameId].rotation();

  flange->actual->position.trans() = pino.data.oMf[flangeFrameId].translation();
  flange->actual->position.rot() = pino.data.oMf[flangeFrameId].rotation();

  updateFramePlacements(pino.model, pino.data);

  // tcp's Jacobian & dJ_dt & velovity
  Eigen::Matrix<double,6,7> Jtemp;
  Eigen::Matrix<double,6,7> dJtemp;
  Jtemp.fill(0);
  pinocchio::getFrameJacobian(pino.model, pino.data, tcpFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jtemp);
  Jtcp.setJ(Jtemp);
//  Jtcp.activeUpdateJMark();

  dJtemp.fill(0);
  pinocchio::getFrameJacobianTimeVariation(pino.model, pino.data, tcpFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, dJtemp);
  Jtcp.setdJ(dJtemp);

  tcp->actual->vel = Jtcp.J() * joint->actual->vel;

  // flange's Jacobian & dJ_dt & velovity & force
  Jtemp.fill(0);
  pinocchio::getFrameJacobian(pino.model, pino.data, flangeFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, Jtemp);
  Jflange.setJ(Jtemp);

  dJtemp.fill(0);
  pinocchio::getFrameJacobianTimeVariation(pino.model, pino.data, flangeFrameId, pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, dJtemp);
  Jflange.setdJ(dJtemp);

  flange->actual->vel = Jflange.J() * joint->actual->vel;

  // frame force
  tcp->actual->force = CD.forceProjection<7>((joint->actual->force), Jtcp);
  flange->actual->force = CD.forceProjection<7>((joint->actual->force), Jflange);

  pinocchio::crba(pino.model, pino.data, joint->actual->position);

  JD.M = pino.data.M;
  for(int i = 0; i < JD.nJoints ;i++)
  {
    for(int j = 0; j < i;j++)
    {
      JD.M(i,j) = JD.M(j,i);
    }
  }

  CD.lambdaProjection<7>(JD.M, Jtcp);
  CD.computeH<7>(Jtcp);

  CD_flange.lambdaProjection<7>(JD.M, Jflange);
  CD_flange.computeH<7>(Jflange);
}