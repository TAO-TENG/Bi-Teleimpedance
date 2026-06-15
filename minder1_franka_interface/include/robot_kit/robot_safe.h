#ifndef ROBOT_SAFE_H
#define ROBOT_SAFE_H

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <math.h>
#include <iostream>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <robot_kit/pose.h>
#include <robot_kit/robot_state.h>

class Cartesian_Safe{
public:
  Eigen::Matrix<double,3,1> maxT;
  Eigen::Matrix<double,3,1> minT;
  Eigen::Matrix<double,3,1> maxR;
  Eigen::Matrix<double,3,1> minR;

  bool transSaftActive;
  bool TransSafeOn;
  bool RotSafeOn;

  int transSaftActiveNum;
  int maxActiveNum;

  Cartesian_Safe(){
    maxT.fill(std::numeric_limits<double>::max());
    maxR.fill(std::numeric_limits<double>::max());
    minT.fill(std::numeric_limits<double>::min());
    minR.fill(std::numeric_limits<double>::min());
    transSaftActive = false;
    transSaftActiveNum = 0;
    maxActiveNum = 10;

    TransSafeOn = false;
    RotSafeOn = false;
  }

  bool active(Pose state){
    transSaftActive = false;
    if(TransSafeOn){
      for (int i=0;i<3;++i) {
        if(maxT[i] < state.trans()[i]) transSaftActive = true;
        if(minT[i] > state.trans()[i]) transSaftActive = true;
      }
    }

    if(RotSafeOn){
      Eigen::Matrix<double,3,1> rpy = state.rpy();
      for (int i=0;i<3;++i) {
        if(maxT[i] < rpy[i]) transSaftActive = true;
        if(minT[i] > rpy[i]) transSaftActive = true;
      }
    }

    if(transSaftActive){
      std::cout << "\n!!!!!!!!!触发笛卡尔位置安全边界!!!!!!!!!!!" << std::endl;
      std::cout << "Pose  " << state << std::endl;
      std::cout << "!!!!!!!!!触发笛卡尔位置安全边界!!!!!!!!!!!\n" << std::endl;
      transSaftActiveNum = transSaftActiveNum + 1;
    }else{
      transSaftActiveNum = 0;
    }

    if(transSaftActiveNum > maxActiveNum){
      rclcpp::shutdown();
      return true;
    }
    return false;
  }

  void setMaxActiveNum(int num_){
    maxActiveNum = num_;
  }

  void setMaxT(Eigen::Matrix<double,3,1> maxT_){
    maxT = maxT_;
  }

  void setMaxT(double X, double Y, double Z){
    maxT << X,Y,Z;
  }

  void setMaxR(Eigen::Matrix<double,3,1> maxR_){
    maxR = maxR_;
  }

  void setMaxR(double X, double Y, double Z){
    maxR << X,Y,Z;
  }

  void setMinT(Eigen::Matrix<double,3,1> minT_){
    minT = minT_;
  }

  void setMinT(double X, double Y, double Z){
    minT << X,Y,Z;
  }

  void setMinR(Eigen::Matrix<double,3,1> minR_){
    minR = minR_;
  }

  void setMinR(double X, double Y, double Z){
    minR << X,Y,Z;
  }

};

template <size_t N>
class Velocity_Safe{
public:
  double maxTransVel;
  double maxRotVel;
  Eigen::Matrix<double,N,1> maxJoinVel;

  bool transSaftActive;
  bool jointSaftActive;
  bool TransSafeOn;
  bool RotSafeOn;
  bool JointSafeOn;


  int transSaftActiveNum;
  int jointSaftActiveNum;
  int maxActiveNum;

  Velocity_Safe(){
    maxTransVel = std::numeric_limits<double>::max();
    maxRotVel = std::numeric_limits<double>::max();
    maxJoinVel.fill(std::numeric_limits<double>::max());
    transSaftActive = false;
    jointSaftActive = false;
    transSaftActiveNum = 0;
    jointSaftActiveNum = 0;
    maxActiveNum = 10;

    TransSafeOn = false;
    RotSafeOn = false;
    JointSafeOn = false;
  }


  bool activeTrans(Eigen::Matrix<double,6,1> vel){
    transSaftActive = false;
    if(TransSafeOn){
      if(vel.head(3).norm() > maxTransVel)  transSaftActive = true;
    }

    if(RotSafeOn){
      if(vel.tail(3).norm() > maxRotVel)  transSaftActive = true;
    }

    if(transSaftActive){
      std::cout << "\n!!!!!!!!!触发笛卡尔速度安全边界!!!!!!!!!!!" << std::endl;
      std::cout << "Vel  " << vel.transpose() << std::endl;
      std::cout << "!!!!!!!!!触发笛卡尔速度安全边界!!!!!!!!!!!\n" << std::endl;
      transSaftActiveNum = transSaftActiveNum + 1;
    }else{
      transSaftActiveNum = 0;
    }

    if(transSaftActiveNum > maxActiveNum){
      rclcpp::shutdown();
      return true;
    }
    return false;
  }

  bool activeJoint(Eigen::Matrix<double,N,1> vel){
    jointSaftActive = false;

    if(JointSafeOn){
      for (int i=0;i<N;++i) {
        if(std::abs(vel[i]) >  maxJoinVel[i])  jointSaftActive = true;
      }
    }

    if(jointSaftActive){
      std::cout << "\n!!!!!!!!!触发关节速度安全边界!!!!!!!!!!!" << std::endl;
      std::cout << "Vel  " << vel.transpose() << std::endl;
      std::cout << "!!!!!!!!!触发关节速度安全边界!!!!!!!!!!!\n" << std::endl;
      jointSaftActiveNum = jointSaftActiveNum + 1;
    }else{
      jointSaftActiveNum = 0;
    }

    if(jointSaftActiveNum > maxActiveNum){
      rclcpp::shutdown();
      return true;
    }
    return false;
  }

  void setMaxActiveNum(int num_){
    maxActiveNum = num_;
  }

  void setMaxTransVel(double maxTransVel_){
    maxTransVel = maxTransVel_;
  }

  void setMaxRotVel(double maxRotVel_){
    maxRotVel = maxRotVel_;
  }

  void setMaxJointVel(Eigen::Matrix<double,N,1> velJoint_){
    maxJoinVel = velJoint_;
  }

};

template<size_t N>
class Torque_Safe{
private:
  Eigen::Matrix<double,N,1> Tprev;
  Eigen::Matrix<double,N,1> dT;
   bool TprevInited;
public:
  Eigen::Matrix<double,N,1> Tmax;
  Eigen::Matrix<double,N,1> dTmax;
  Eigen::Matrix<double,N,1> maxmax_multiple;


  bool TmaxActive;
  bool TmaxmaxActive;
  bool dTmaxActive;
  int TmaxActiveNum;
  int dTmaxActiveNum;
  int maxActiveNum;

  bool TmaxOn;
  bool dTmaxOn;

  Torque_Safe(){
    Tmax.fill(std::numeric_limits<double>::max());
    dTmax.fill(std::numeric_limits<double>::max());
    Tprev.fill(0);
    TprevInited = false;
    TmaxActive = false;
    TmaxmaxActive = false;
    dTmaxActive = false;
    maxActiveNum = 10;
    TmaxOn = false;
    dTmaxOn = false;
    maxmax_multiple.fill(1.0);
  }


  bool active(Eigen::Matrix<double,N,1> Tcommand, double duration){
    TmaxActive = false;
    if(TmaxOn){
      for (int i=0;i<N;++i) {
        if(Tmax[i] * maxmax_multiple[i] < Tcommand[i] + 1e-3) TmaxActive = true;
        if(-Tmax[i] * maxmax_multiple[i] > Tcommand[i] - 1e-3) TmaxActive = true;
      }
    }

    if(TmaxActive){
      std::cout << "\n!!!!!!!!!触发力矩过大限制!!!!!!!!!!!" << std::endl;
      std::cout << "torque command  " << Tcommand.transpose() << std::endl;
      std::cout << "!!!!!!!!!触发力矩过大限制!!!!!!!!!!!\n" << std::endl;
      TmaxActiveNum++;
    }else {
      TmaxActiveNum = 0;
    }

    dTmaxActive = false;
    if(!TprevInited){
      TprevInited = true;
    }else{
      if(dTmaxOn){
        dT = (Tcommand - Tprev) / duration;
        for (int i=0; i<N; ++i) {
          if(dTmax[i] < abs(dT[i])) dTmaxActive = true;
        }
      }
    }
    Tprev = Tcommand;

    if(dTmaxActive){
      std::cout << "\n!!!!!!!!!触发力矩变化率过大限制!!!!!!!!!!!" << std::endl;
      std::cout << "torque command  " << Tcommand.transpose() << std::endl;
      std::cout << "diff torque command  " << dT.transpose() << std::endl;
      std::cout << "!!!!!!!!!触发力矩变化率过大限制!!!!!!!!!!!\n" << std::endl;
      dTmaxActiveNum = dTmaxActiveNum + 1;
    }else{
      dTmaxActiveNum = 0;
    }

    if(dTmaxActiveNum > maxActiveNum || TmaxActiveNum > maxActiveNum){
      rclcpp::shutdown();
      return true;
    }
    return false;
  }

  void setMaxActiveNum(int maxdTmaxActiveNum_){
    maxActiveNum = maxdTmaxActiveNum_;
  }

  void setTmax(Eigen::Matrix<double,N,1> Tmax_){
    Tmax = Tmax_;
  }

  void setdTmax(Eigen::Matrix<double,N,1> dTmax_){
    dTmax = dTmax_;
  }


};


#endif //ROBOT_SAFE_H
