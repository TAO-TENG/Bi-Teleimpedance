#ifndef ROBOT_CARTESIAN_TRAJECTORY
#define ROBOT_CARTESIAN_TRAJECTORY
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
#include <robot_kit/common_tools.h>

enum Trajectory_Mode{
  stop,
  point_stop,
  jog,
  work,
  moveL, // todo
  servoL // todo
};

enum Rot_Interpolation_Mode{

};

struct Trajectory_Point_State
{
  Pose pose;
  double vel_t;
  double acc_t;
  double vel_r;
  double acc_r;

  Trajectory_Point_State(Pose _pose){
    pose = _pose;
    vel_t = 0;
    acc_t = 0;
    vel_r = 0;
    acc_r = 0;
  }

  Trajectory_Point_State(Pose _pose, double _vel_t, double _acc_t, double _vel_r, double _acc_r){
    pose = _pose;
    vel_t = _vel_t;
    acc_t = _acc_t;
    vel_r = _vel_r;
    acc_r = _acc_r;
  }
};

enum Work_Flow{
  restBeforeStart,
  toStartPose,
  startRest,
  working,
  workedRest,
  toEndPose,
  returnStartPose,
  endRest,
  end
};


struct Work_Parameter{
  Pose startPose = Pose(Eigen::Matrix<double,4,4>::Identity());
  Pose endPose = Pose(Eigen::Matrix<double,4,4>::Identity());
  double timer;

  void set(Pose _startPose, Pose _endPose){
    startPose = _startPose;
    endPose = _endPose;
    timer = 0;
  }

  void set(Pose _startPose){
    startPose = _startPose;
    endPose = startPose;
    timer = 0;
  }
};

struct Spiral_State{

  Pose SpiralPose;
  Pose lastPose;
  bool SpiralStart = false;
  bool SpiralOver = false;

  double span = 0.001;
  double radiusMax = 0.003;
  double radiusMin = 0.000;
  double period = 3;
  double velMax = 0.01;
  double totalTime = 0;
  double radiusDirection = 1;

  double radius = 0;
  double theta = 0;
  void init(Pose pose){
//    SpiralStart = true;
    SpiralPose = pose;
    lastPose = pose;
  }
//  TimerClock timer;
};


class Cartesian_trajectory{
private:
  int keyValue;
  std::mutex keyMutex;
  int enter_keyValue = 10;

public:
  Trajectory_Mode mode;
  double maxVel_t = 0.3;
  double maxAcc_t = 1.0;
  double maxVel_r = 1.0;
  double maxAcc_r = 3.0;

  double defaultVel_t = 0.03;
  double defaultAcc_t = 0.2;
  double defaultVel_r = 0.2;
  double defaultAcc_r = 0.5;

  double arrivalVel_t = 0;
  double arrivalVel_r = 0;

  std::deque<Trajectory_Point_State> points;


  bool trSync; // trans & rot Sync arrivel at same time
  bool point_t_arrivel;
  bool point_r_arrivel;

  double acc_decay_t;
  double acc_decay_r;

  double angle;
  double distance;

  Trajectory_Point_State point_target;
  Trajectory_Point_State point_now;
  Trajectory_Point_State point_last;

  Eigen::Quaternion<double> q_target;
  Eigen::Quaternion<double> q_now;
  Eigen::Quaternion<double> q_delta;
  Eigen::Matrix<double,3,1> axis;
  Eigen::AngleAxis<double> aa_delta;

  Work_Parameter wp;
  Work_Flow wf;

  Cartesian_trajectory():point_target(Pose(Eigen::Matrix<double,4,4>::Identity())), point_now(Pose(Eigen::Matrix<double,4,4>::Identity())), point_last(Pose(Eigen::Matrix<double,4,4>::Identity()))
  {
    trSync = false;
    point_t_arrivel = false;
    point_r_arrivel = false;
    mode = Trajectory_Mode::stop;
    scanKeyboard_run();
  }

  void resert()
  {
    points.clear();
    point_target.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    point_now.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    point_last.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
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

  void workStart(Pose _robot_pose, Pose _startPose){
    points.clear();
    wp.set(_startPose);

    point_now.pose = _robot_pose;
    q_now = Eigen::Quaternion<double>(_robot_pose.rot());
    point_now.vel_t = 0;
    point_now.vel_r = 0;
    point_now.acc_t = 0;
    point_now.acc_r = 0;
    mode = Trajectory_Mode::work;
    wf = Work_Flow::restBeforeStart;
    addTrajectory(wp.startPose);
    point_t_arrivel = true;
    point_r_arrivel = true;
  }

  void mode_switch(Pose _robot_pose, Trajectory_Mode _mode){
    //    point_now.pose = _robot_pose;
    point_now.pose.trans() = _robot_pose.trans();
    point_now.pose.rot() = _robot_pose.rot();
    q_now = Eigen::Quaternion<double>(_robot_pose.rot());
    point_now.vel_t = 0;
    point_now.vel_r = 0;
    point_now.acc_t = 0;
    point_now.acc_r = 0;
    mode = _mode;
    if(mode == Trajectory_Mode::point_stop){
      rest();
      point_t_arrivel = true;
      point_r_arrivel = true;
      return;
    }
    if(mode != Trajectory_Mode::stop && mode != Trajectory_Mode::work){
      if(points.size()>0){
        point_target = points.front();
        points.pop_front();
      }else{
        point_target = _robot_pose;
        mode = Trajectory_Mode::stop;
      }
      q_target = Eigen::Quaternion<double>(point_target.pose.rot());
    }else{
      stop();
    }
    point_t_arrivel = false;
    point_r_arrivel = false;
  }

  void stop(){
    point_now.vel_t = 0;
    point_now.vel_r = 0;
    point_now.acc_t = 0;
    point_now.acc_r = 0;
    mode = Trajectory_Mode::stop;
  }

  void rest(){
    if(getKeyValue() == enter_keyValue){
      if(point_t_arrivel && point_r_arrivel){
        if(points.size()>0){
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else{
          stop();
        }
      }
    }
  }

  Pose getSpiralPose(Spiral_State& spiral, double duration){
    if(getKeyValue() == enter_keyValue){
      if(!spiral.SpiralStart){
        spiral.SpiralStart = true;
      }else if(spiral.SpiralStart && !spiral.SpiralOver){
        spiral.SpiralOver = true;
      }
    }
    if(!spiral.SpiralStart) return spiral.SpiralPose;

    if(spiral.SpiralOver) return spiral.lastPose;



    spiral.totalTime += duration;
    if(spiral.radius * std::sin(2 * M_PI * duration / spiral.period) / duration > spiral.velMax){
      double deltaTheta = std::asin(spiral.velMax * duration / spiral.radius);
      spiral.radius = spiral.radius + spiral.span * deltaTheta / 2 / M_PI * spiral.radiusDirection;
      spiral.theta += deltaTheta;
    }else{
      spiral.radius = spiral.radius + spiral.span * duration / spiral.period * spiral.radiusDirection;
      spiral.theta += duration / spiral.period * 2 * M_PI;
    }
    if(spiral.theta > 2 * M_PI){
      spiral.theta -= 2 * M_PI;
    }
    if(spiral.radius > spiral.radiusMax){
      spiral.radius = spiral.radiusMax;
      spiral.radiusDirection = -1.0;
    }else if(spiral.radius < 0){
      spiral.radius = 0.0;
      spiral.radiusDirection = 1.0;
    }

    Pose ret = spiral.SpiralPose;
    ret.trans()[0] = spiral.SpiralPose.trans()[0] + spiral.radius * std::cos(spiral.theta);
    ret.trans()[1] = spiral.SpiralPose.trans()[1] + spiral.radius * std::sin(spiral.theta);
    spiral.lastPose = ret;
    return ret;
  }


  Pose getSpiralCirclePose(Spiral_State& spiral, double duration){
    if(getKeyValue() == enter_keyValue){
      if(!spiral.SpiralStart){
        spiral.SpiralStart = true;
        spiral.radiusDirection = 1;
      }else if(spiral.SpiralStart && !spiral.SpiralOver){
        spiral.SpiralOver = true;
        spiral.radiusDirection = -1;
      }
    }
    if(!spiral.SpiralStart) return spiral.SpiralPose;

    spiral.totalTime += duration;
    if(spiral.radius * std::sin(2 * M_PI * duration / spiral.period) / duration > spiral.velMax){
      double deltaTheta = std::asin(spiral.velMax * duration / spiral.radius);
      spiral.radius = spiral.radius + spiral.span * deltaTheta / 2 / M_PI * spiral.radiusDirection;
      spiral.theta += deltaTheta;
    }else{
      spiral.radius = spiral.radius + spiral.span * duration / spiral.period * spiral.radiusDirection;
      spiral.theta += duration / spiral.period * 2 * M_PI;
    }
    if(spiral.theta > 2 * M_PI){
      spiral.theta -= 2 * M_PI;
    }
    if(spiral.radius > spiral.radiusMax){
      spiral.radius = spiral.radiusMax;
    }

    if(spiral.radius < 0.0){
      spiral.radius = 0.0;
      if(spiral.SpiralOver) return spiral.lastPose;
    }

    Pose ret = spiral.SpiralPose;
    ret.trans()[0] = spiral.SpiralPose.trans()[0] + spiral.radius * std::cos(spiral.theta);
    ret.trans()[1] = spiral.SpiralPose.trans()[1] + spiral.radius * std::sin(spiral.theta);
    spiral.lastPose = ret;
    return ret;
  }


  Eigen::Matrix<double,3,1> getSpiralCircleDeltaAuto(bool start, Spiral_State& spiral, double duration){
    Eigen::Matrix<double,3,1> ret;
    ret.setZero();

      if(!spiral.SpiralStart && start){
        spiral.SpiralStart = true;
        spiral.SpiralOver = false;
        spiral.radiusDirection = 1;
      }else if(spiral.SpiralStart && !spiral.SpiralOver && !start){
        spiral.SpiralOver = true;
        spiral.radiusDirection = -1;
      }

    if(!spiral.SpiralStart) return ret;

    spiral.totalTime += duration;
    if(spiral.radius * std::sin(2 * M_PI * duration / spiral.period) / duration > spiral.velMax){
      double deltaTheta = std::asin(spiral.velMax * duration / spiral.radius);
      spiral.radius = spiral.radius + spiral.span * deltaTheta / 2 / M_PI * spiral.radiusDirection;
      spiral.theta += deltaTheta;
    }else{
      spiral.radius = spiral.radius + spiral.span * duration / spiral.period * spiral.radiusDirection;
      spiral.theta += duration / spiral.period * 2 * M_PI;
    }
    if(spiral.theta > 2 * M_PI){
      spiral.theta -= 2 * M_PI;
    }
    if(spiral.radius > spiral.radiusMax){
      spiral.radius = spiral.radiusMax;
      spiral.radiusDirection = -1;
    }

    if(spiral.radius < spiral.radiusMin && spiral.radiusDirection < 0.0 && !spiral.SpiralOver){
      spiral.radiusDirection = 1;
    }

    if(spiral.radius < 0.0 && spiral.radiusDirection < 0.0){
      spiral.radius = 0.0;
      spiral.radiusDirection = 1;
      if(spiral.SpiralOver){
        ret.setZero();
        spiral.SpiralStart = false;
        return ret;
      }
    }

    ret[0] = spiral.radius * std::cos(spiral.theta);
    ret[1] = spiral.radius * std::sin(spiral.theta);
    ret[2] = 0;
    return ret;
  }

  Pose getNextPose(double duration)
  {
    point_last = point_now;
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
        if(points.size()>0 && getKeyValue() == enter_keyValue){
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else if(points.size()<=0){
          stop();
        }
      }
      break;

    case Trajectory_Mode::moveL:
      //      arrivalVel_t = std::min(point_target.vel_t, points[0].vel_t);
      //      arrivalVel_r = std::min(point_target.vel_r, points[0].vel_r);
      //to do
      break;

    case Trajectory_Mode::servoL:
      //to do
      break;

    default:
      break;
    }
    return point_now.pose;
  }

  Pose getNextWorkPose(Pose actPose, double duration){
    if(mode != Trajectory_Mode::work) return point_now.pose;
    point_last = point_now;
    wp.timer = wp.timer + duration;
    switch(wf){
    case(Work_Flow::restBeforeStart):
      if(getKeyValue() == enter_keyValue){
        if(points.size() > 0){
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
          wf = Work_Flow::toStartPose;
          wp.timer = 0;
        }else{
          stop();
        }
      }
      break;
    case(Work_Flow::toStartPose):
      nextTrans(duration);
      nextRot(duration);
      if(point_t_arrivel && point_r_arrivel){
        if(points.size()>0){
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else{
          wf = Work_Flow::startRest;
          wp.timer = 0;
        }
      }
      break;
    case(Work_Flow::startRest):
      if(wp.timer > 2.0 && getKeyValue() == enter_keyValue){
        wf = Work_Flow::working;
        wp.timer = 0;
      }
      break;
    case(Work_Flow::working):
    {
      if(true){
        point_now.pose.trans() = point_last.pose.trans();
      }else{
        point_now.pose.trans() = point_last.pose.trans();
      }
      point_now.pose.rot() = point_last.pose.rot();

      if(getKeyValue() == enter_keyValue){
        wf = Work_Flow::workedRest;
        wp.timer = 0;
      }
    }
      break;
    case(Work_Flow::workedRest):
      if(getKeyValue() == enter_keyValue){
        wf = Work_Flow::workedRest;
        wp.endPose.trans() = actPose.trans();
        addTrajectory(wp.endPose, defaultVel_t, maxAcc_t, defaultVel_r, maxAcc_r);
//        q_target = Eigen::Quaternion<double>(point_target.pose.rot());
//        q_now = Eigen::Quaternion<double>(actPose.rot());
        wp.timer = 0;
      }
      break;

    case(Work_Flow::toEndPose):
      nextTrans(duration);
      nextRot(duration);
      if(point_t_arrivel && point_r_arrivel){
        if(points.size()>0){
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else{
          wf = Work_Flow::returnStartPose;
          addTrajectory(wp.startPose, defaultVel_t, defaultAcc_t, defaultVel_r, defaultAcc_r);
          q_now = Eigen::Quaternion<double>(actPose.rot());
//          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          wp.timer = 0;
        }
      }
      break;
    case(Work_Flow::returnStartPose):
      nextTrans(duration);
      nextRot(duration);
      if(point_t_arrivel && point_r_arrivel){
        if(points.size()>0){
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());
          points.pop_front();
          point_t_arrivel = false;
          point_r_arrivel = false;
        }else{
          wf = endRest;
          wp.timer = 0;
        }
      }
      break;
    case(Work_Flow::endRest):
      wp.timer = wp.timer + duration;
      if(wp.timer > 2.0){
        wf = Work_Flow::end;
        wp.timer = 0;
      }
      break;
    case(Work_Flow::end):
      stop();
      break;
    }
    return point_now.pose;
  }

  Eigen::Matrix<double,3,1> nextTrans(double duration){
    double distance = (point_last.pose.trans() - point_target.pose.trans()).norm();
    if(distance < 5e-6)
    {
      point_now.vel_t = 0;
      point_now.acc_t = 0;
      point_now.pose.trans() = point_target.pose.trans();
      point_t_arrivel = true;
      return point_target.pose.trans();
    }

    // 到目标点的减速度
    acc_decay_t = std::pow(point_last.vel_t, 2) / (2 * distance);

    if(acc_decay_t >= point_target.acc_t)
    {
      point_now.vel_t = std::max((point_last.vel_t - acc_decay_t * duration), 0.0);
      point_now.acc_t = - acc_decay_t;
    }
    else if(point_last.vel_t < point_target.vel_t)
    {
      point_now.vel_t = std::min(point_target.vel_t, point_last.vel_t + point_target.acc_t * duration);
      point_now.acc_t = point_target.acc_t;
    }
    else if(point_last.vel_t <= point_target.vel_t + point_target.acc_t * duration)
    {
      point_now.vel_t = point_target.vel_t;
      point_now.acc_t = 0;
    }
    else if(point_last.vel_t > point_target.vel_t)
    {
      point_now.vel_t = std::max(point_target.vel_t, point_last.vel_t - point_target.acc_t * duration);
      point_target.acc_t = -point_target.acc_t;
    }

    if(point_now.vel_t * duration < distance)
    {
      point_now.pose.trans() = (point_target.pose.trans() - point_last.pose.trans()) / distance * point_now.vel_t * duration + point_last.pose.trans();
    }
    else
    {
      point_now.pose.trans() = point_target.pose.trans();
      point_t_arrivel = true;
    }
    return point_now.pose.trans();
  }

  Eigen::Matrix<double,3,3> nextRot(double duration){
    Eigen::Quaternion<double> q_last = q_now;
    angle = q_target.angularDistance(q_last);

    if(angle < 5e-5)
    {
      point_now.vel_r = 0;
      point_now.acc_r = 0;
      point_now.pose.rot() = point_target.pose.rot();
      point_r_arrivel = true;
      return point_target.pose.rot();
    }

    acc_decay_r = std::pow(point_last.vel_r, 2) / (2 * angle);

    if(acc_decay_r >= point_target.acc_r)
    {
      point_now.vel_r = std::max((point_last.vel_r - acc_decay_r * duration), 0.0);
      point_now.acc_r = -acc_decay_r;
    }
    else if(point_last.vel_r < point_target.vel_r)
    {
      point_now.vel_r = std::min(point_target.vel_r, point_last.vel_r + point_target.acc_r * duration);
      point_now.acc_r = point_target.acc_r;
    }
    else if(point_last.vel_r <=  point_target.vel_r + point_target.acc_r * duration)
    {
      point_now.vel_r = point_target.vel_r;
      point_now.acc_r = 0;
    }
    else if(point_last.vel_r >  point_target.vel_r)
    {
      point_now.vel_r = std::max(point_target.vel_r, point_last.vel_r - point_target.acc_r * duration);
      point_target.acc_r = -point_target.acc_r;
    }

    if(point_now.vel_r * duration < angle)
    {
      if(q_target.dot(q_last) < 0){
        q_last.coeffs() = - q_last.coeffs();
      }
      //      Eigen::Quaternion<double> q_delta = q_target * q_last.inverse();
      //      Eigen::Matrix<double,3,1> axis = q_delta.coeffs().head(3);
      //      axis.normalize();
      //      Eigen::AngleAxis<double> aa_delta(point_now.vel_r * duration, axis);
      q_last.normalize();
      q_delta = q_target * q_last.conjugate();
      axis = q_delta.coeffs().head(3);
      axis.normalize();
      aa_delta.axis() = axis;
      aa_delta.angle() = point_now.vel_r * duration;
      point_now.pose.rot() = aa_delta.matrix() * point_last.pose.rot();
      q_now = Eigen::Quaternion<double>(point_now.pose.rot());
    }
    else{
      point_now.pose.rot() = point_target.pose.rot();
      point_r_arrivel = true;
    }
    return point_now.pose.rot();
  }

  void scanKeyboard_run()
  {
    std::thread t1(&Cartesian_trajectory::scanKeyboard, this);
    t1.detach();
  }

  int getKeyValue()
  {
    int ret;
    keyMutex.lock();
    ret = keyValue;
    keyValue = -1;
    keyMutex.unlock();
    return ret;
  }

  int scanKeyboard()
  {
    while(ros::ok() && !ros::isShuttingDown()){
      int key;
      struct termios new_settings;
      struct termios stored_settings;
      tcgetattr(0,&stored_settings);
      new_settings = stored_settings;
      new_settings.c_lflag &= (~ICANON);
      new_settings.c_cc[VTIME] = 0;
      tcgetattr(0,&stored_settings);
      new_settings.c_cc[VMIN] = 1;
      tcsetattr(0,TCSANOW,&new_settings);
      key = getchar();
      tcsetattr(0,TCSANOW,&stored_settings);
      keyMutex.lock();
      keyValue = key;
      keyMutex.unlock();
    }
  }

};


#endif //ROBOT_CARTESIAN_TRAJECTORY
