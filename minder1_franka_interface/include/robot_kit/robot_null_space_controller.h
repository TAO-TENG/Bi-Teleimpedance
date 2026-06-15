#ifndef ROBOT_NULL_SPACE_CONTROLLER_H
#define ROBOT_NULL_SPACE_CONTROLLER_H
#include <unistd.h>
#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Dense>
#include <Eigen/Dense>
#include <control_toolbox/filters.hpp>
#include <imp/imp_controller.h>
#include <robot_kit/robot_kinematics.h>

class Null_Space_Controller{
public:
  bool isStaticNull;
  double AGConfig;

  Impedance<7> IVC; // Impedance Null Velocity Controller
  Impedance<7> IPC; // Impedance Null Position Controller
  Eigen::Matrix<Impedance_Parameters,7,1> IVP; // Impedance Null Velocity Paramter
  Eigen::Matrix<Impedance_Parameters,7,1> IPP; // Impedance Null Position Paramter
  Eigen::Matrix<double,7,1> nullAcc; // Impedance Null Position Paramter

  double Hzc;
  double actual_null_angle;
  double target_null_angle;
  double actual_null_angle_prev;
  double actual_null_vel;

  double min_null_angle;
  double max_null_angle;
  double max_velocity;
  double soft_min_vel;
  double soft_max_vel;
  double max_acc;
  double pose_imp_var_range; // Null Position Impedance Paramter varity range
  double vel_imp_var_range; // Null Position Impedance Paramter varity range

  double min_pose_percent;
  double max_pose_percent;
  double vel_over_percent;
  Null_Space_Controller(double Hzc_){
    Hzc = Hzc_;

    isStaticNull = false;
    AGConfig = 0.0;

    actual_null_vel = 0;
    actual_null_angle = actual_null_angle_prev = 0;
    min_pose_percent = max_pose_percent = vel_over_percent = 0;
    IVP[0].setHDK(5,80,0);
    IVP[1].setHDK(5,120,0);
    IVP[2].setHDK(2,40,0);
    IVP[3].setHDK(2,40,0);
    IVP[4].setHDK(1,5,0);
    IVP[5].setHDK(1,5,0);
    IVP[6].setHDK(1,5,0);

//    IPP[0].setHDK(2,100,1000);
//    IPP[1].setHDK(3,85,500);
//    IPP[2].setHDK(1,70,1000);
//    IPP[3].setHDK(1,50,500);
//    IPP[0].setHDK(2,52,300);
//    IPP[1].setHDK(3,45,150);
//    IPP[2].setHDK(1,36,300);
//    IPP[3].setHDK(1,25,150);

    IPP[0].setHDK(4,140,1000);
    IPP[1].setHDK(4,140,1000);
    IPP[2].setHDK(2,60,800);
    IPP[3].setHDK(2,60,600);
    IPP[4].setHDK(1,40,500);
    IPP[5].setHDK(1,25,150);
    IPP[6].setHDK(1,25,150);

    IVC.setHDK<0>(5,0,0);
    IVC.setHDK<1>(5,0,0);
    IVC.setHDK<2>(2,0,0);
    IVC.setHDK<3>(2,0,0);
    IVC.setHDK<4>(1,0,0);
    IVC.setHDK<5>(1,0,0);
    IVC.setHDK<6>(1,0,0);

    IPC.setHDK<0>(5,0,0);
    IPC.setHDK<1>(5,0,0);
    IPC.setHDK<2>(2,0,0);
    IPC.setHDK<3>(2,0,0);
    IPC.setHDK<4>(1,0,0);
    IPC.setHDK<5>(1,0,0);
    IPC.setHDK<6>(1,0,0);

    min_null_angle = -60 * M_PI/180.0;
    max_null_angle = 60 * M_PI/180.0;
    max_velocity = 40 * M_PI / 180.0;
    max_acc = 3 * M_PI;
    pose_imp_var_range = 10 * M_PI / 180.0;
    vel_imp_var_range = std::max(max_velocity, 10.0 * M_PI / 180.0);
  }

  void updateState(double actual_null_angle_)
  {
    if(isStaticNull){
      for (int i =0;i<7;++i) {
        IPC.D()[i] = IPP[i].D;
        IPC.K()[i] = IPP[i].K;
        IVC.D()[i] = 0;
        IVC.K()[i] = 0;
      }
      target_null_angle = AGConfig;
      return;
    }
    actual_null_angle_prev = actual_null_angle;
    actual_null_angle = actual_null_angle_;
    computeNullVel();

    double min_pose_imp_var_range = (max_null_angle - min_null_angle) / 2.0;
    min_pose_percent = saturate((1 - (actual_null_angle - min_null_angle) / std::min(pose_imp_var_range, min_pose_imp_var_range)),0.0,1.0);
    max_pose_percent = saturate((1 - (max_null_angle - actual_null_angle) / std::min(pose_imp_var_range, min_pose_imp_var_range)),0.0,1.0);

    if(min_pose_percent >= 1.0){
      target_null_angle = min_null_angle;
    }else if(max_pose_percent >= 1.0){
      target_null_angle = max_null_angle;
    }else{
      target_null_angle = actual_null_angle;
    }

    for (int i =0;i<7;++i) {
      IPC.D()[i] = IPP[i].D * std::max(min_pose_percent, max_pose_percent);
      if(min_pose_percent >= 1.0 || max_pose_percent >= 1.0){
        IPC.K()[i] = IPP[i].K;
      }
    }
    soft_min_vel = -max_velocity * (1 - min_pose_percent);
    soft_max_vel =  max_velocity * (1 - max_pose_percent);

    vel_imp_var_range = std::max(std::min(-soft_min_vel, soft_max_vel), 10.0 * M_PI / 180.0);
    vel_over_percent = saturate(std::max(soft_min_vel - actual_null_vel, actual_null_vel - soft_max_vel) / vel_imp_var_range, 0.0, 1.0);
    for (int i =0;i<7;++i) {
      IVC.D()[i] = IVP[i].D * vel_over_percent;
    }
  }

  double getTargetNullAngle(void)
  {
    return target_null_angle;
  }

  Eigen::Matrix<double,7,1> getNullAcc(State_Joint<7>* JTP, State_Joint<7>* JAP)
  {
    nullAcc = IVC.estimateActAcc(JTP, JAP) + IPC.estimateActAcc(JTP, JAP);
    return nullAcc;
  }


private:

  double saturate( double val,  double min_val,  double max_val)
  {
    return std::min(std::max(val, min_val), max_val);
  }

  void computeNullVel()
  {
    actual_null_vel = filters::exponentialSmoothing((actual_null_angle - actual_null_angle_prev) * Hzc, actual_null_vel, 0.1);
  }
};

#endif //ROBOT_NULL_SPACE_CONTROLLER_H
