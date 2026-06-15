#ifndef ROBOT_JOINT_TRAJECTORY
#define ROBOT_JOINT_TRAJECTORY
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
#include <termios.h>
#include <mutex>
#include <thread>

enum Joint_Trajectory_Mode{
  stop,
  point_stop,
  jog,
  moveJ, // todo
  servoJ, // todo
  sinMove
};

template <size_t N>
struct Trajectory_Joint_State
{
  Eigen::Matrix<double,N,1> q;
  double vel_t;
  double acc_t;
  double vel_r;
  double acc_r;

  Trajectory_Joint_State(Eigen::Matrix<double,N,1> q_){
    q = q_;
    vel_t = 0;
    acc_t = 0;
    vel_r = 0;
    acc_r = 0;
  }

  Trajectory_Joint_State(Eigen::Matrix<double,N,1> q_, double _vel_t, double _acc_t, double _vel_r, double _acc_r){
    q = q_;
    vel_t = _vel_t;
    acc_t = _acc_t;
    vel_r = _vel_r;
    acc_r = _acc_r;
  }
};

template <size_t N>
class Joint_Trajectory{
private:
  int keyValue;

  Joint_Trajectory_Mode mode;
  std::deque<Trajectory_Joint_State<N>> points;
public:
  double maxVel = 1.0;
  double maxAcc = 3.0;

  double defaultVel = 0.2;
  double defaultAcc = 1.0;

  double arrivalVel = 0;

  bool joint_arrivel;

  double acc_decay_t;
  double acc_decay_r;

  double angle;
  double distance;

  Trajectory_Joint_State<N> joint_target;
  Trajectory_Joint_State<N> joint_now;
  Trajectory_Joint_State<N> joint_last;

  Joint_Trajectory():joint_target(Eigen::Matrix<double,N,1>::Identity(), Eigen::Matrix<double,N,1>::Identity(), Eigen::Matrix<double,N,1>::Identity())
  {
    joint_arrivel = false;
    mode = Joint_Trajectory_Mode::stop;
  }


/*
  void resert()
  {
    points.clear();
    joint_target.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    joint_now.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    joint_last.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    trSync = false;
    point_t_arrivel = false;
    point_r_arrivel = false;
    mode = Trajectory_Mode::stop;
  }

  void setDefaultParam(double _vel_t, double _acc_t, double _vel_r, double _acc_r){
    defaultVel_t = _vel_t;
    defaultAcc_t = _acc_t;
    defaultVel_r = _vel_r;
    defaultAcc_r = _acc_r;
  }

  void addTrajectory(Pose _pose)
  {
    points.push_back(Trajectory_Point_State(_pose, defaultVel_t, defaultAcc_t, defaultVel_r, defaultAcc_r));
  }

  void addTrajectory(Pose _pose, double _vel_t, double _acc_t, double _vel_r, double _acc_r)
  {
    if(_vel_t > maxVel_t) _vel_t = maxVel_t;
    if(_acc_t > maxAcc_t) _acc_t = maxAcc_t;
    if(_vel_r > maxVel_r) _vel_r = maxVel_r;
    if(_acc_r > maxAcc_r) _acc_r = maxAcc_r;
    points.push_back(Trajectory_Point_State(_pose, _vel_t, _acc_t, _vel_r, _acc_r));
  }

  void mode_switch(Pose _robot_pose, Trajectory_Mode _mode){
    //    joint_now.pose = _robot_pose;
    joint_now.pose.trans() = _robot_pose.trans();
    joint_now.pose.rot() = _robot_pose.rot();
    q_now = Eigen::Quaternion<double>(_robot_pose.rot());
    joint_now.vel_t = 0;
    joint_now.vel_r = 0;
    joint_now.acc_t = 0;
    joint_now.acc_r = 0;
    mode = _mode;
    if(mode == Trajectory_Mode::point_stop){
      rest();
      point_t_arrivel = true;
      point_r_arrivel = true;
      return;
    }
    if(mode != Trajectory_Mode::stop && mode != Trajectory_Mode::work){
      if(points.size()>0){
        joint_target = points.front();
        points.pop_front();
      }else{
        joint_target = _robot_pose;
        mode = Trajectory_Mode::stop;
      }
      q_target = Eigen::Quaternion<double>(joint_target.pose.rot());
    }else{
      stop();
    }
    point_t_arrivel = false;
    point_r_arrivel = false;
  }

  void stop(){
    joint_now.vel_t = 0;
    joint_now.vel_r = 0;
    joint_now.acc_t = 0;
    joint_now.acc_r = 0;
    mode = Trajectory_Mode::stop;
  }

  void rest(){
    if(getKeyValue() == enter_keyValue){
      if(point_t_arrivel && point_r_arrivel){
        if(points.size()>0){
          joint_target = points.front();
          q_target = Eigen::Quaternion<double>(joint_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else{
          stop();
        }
      }
    }
  }

  Pose getNextPose(double duration)
  {
    joint_last = joint_now;
    switch(mode){
    case Trajectory_Mode::stop:
      arrivalVel_t = 0;
      arrivalVel_r = 0;
      break;

    case Trajectory_Mode::point_stop:
      arrivalVel_t = 0;
      arrivalVel_r = 0;
      if(point_t_arrivel && point_r_arrivel){
        rest();
      }else{
        nextTrans(duration);
        nextRot(duration);
      }
      break;

    case Trajectory_Mode::jog:
      arrivalVel_t = 0;
      arrivalVel_r = 0;
      nextTrans(duration);
      nextRot(duration);
      if(point_t_arrivel && point_r_arrivel){
        if(points.size()>0){
          joint_target = points.front();
          q_target = Eigen::Quaternion<double>(joint_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else{
          stop();
        }
      }
      break;

    case Trajectory_Mode::moveL:
      //      arrivalVel_t = std::min(joint_target.vel_t, points[0].vel_t);
      //      arrivalVel_r = std::min(joint_target.vel_r, points[0].vel_r);
      //to do
      break;

    case Trajectory_Mode::servoL:
      //to do
      break;

    default:
      break;
    }
    return joint_now.pose;
  }

  Eigen::Matrix<double,3,1> nextTrans(double duration){
    double distance = (joint_last.pose.trans() - joint_target.pose.trans()).norm();
    if(distance < 5e-6)
    {
      joint_now.vel_t = 0;
      joint_now.acc_t = 0;
      joint_now.pose.trans() = joint_target.pose.trans();
      point_t_arrivel = true;
      return joint_target.pose.trans();
    }

    // 到目标点的减速度
    acc_decay_t = std::pow(joint_last.vel_t, 2) / (2 * distance);

    if(acc_decay_t >= joint_target.acc_t)
    {
      joint_now.vel_t = std::max((joint_last.vel_t - acc_decay_t * duration), 0.0);
      joint_now.acc_t = - acc_decay_t;
    }
    else if(joint_last.vel_t < joint_target.vel_t)
    {
      joint_now.vel_t = std::min(joint_target.vel_t, joint_last.vel_t + joint_target.acc_t * duration);
      joint_now.acc_t = joint_target.acc_t;
    }
    else if(joint_last.vel_t <= joint_target.vel_t + joint_target.acc_t * duration)
    {
      joint_now.vel_t = joint_target.vel_t;
      joint_now.acc_t = 0;
    }
    else if(joint_last.vel_t > joint_target.vel_t)
    {
      joint_now.vel_t = std::max(joint_target.vel_t, joint_last.vel_t - joint_target.acc_t * duration);
      joint_target.acc_t = -joint_target.acc_t;
    }

    if(joint_now.vel_t * duration < distance)
    {
      joint_now.pose.trans() = (joint_target.pose.trans() - joint_last.pose.trans()) / distance * joint_now.vel_t * duration + joint_last.pose.trans();
    }
    else
    {
      joint_now.pose.trans() = joint_target.pose.trans();
      point_t_arrivel = true;
    }
    return joint_now.pose.trans();
  }
*/
};


#endif //ROBOT_JOINT_TRAJECTORY
