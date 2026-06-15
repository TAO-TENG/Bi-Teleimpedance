#ifndef MPIC_TRAJECTORY
#define MPIC_TRAJECTORY

#include <eigen3/Eigen/Dense>
#include <iostream>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <eigen3/Eigen/Geometry>
#include <robot_kit/pose.h>
#include <termios.h>
#include <mutex>
#include <thread>
#include "ruckig/ruckig.hpp"
#include "robot_kit/key_detect.h"


enum Trajectory_Mode{
  stop,
  jog,
  auto_jog,
  pointWay
};

struct Trajectory_Point_State
{

  Pose pose;
  Eigen::Matrix<double,6,1> Fr;

  double vel_t;
  double acc_t;
  double jerk_t;
  double vel_r;
  double acc_r;
  double jerk_r;

  Trajectory_Point_State(Pose _pose){
    pose = _pose;
    vel_t = 0;
    acc_t = 0;
    jerk_t = 0;
    vel_r = 0;
    acc_r = 0;
    jerk_r = 0;
    Fr.setZero();
  }

  Trajectory_Point_State(Pose _pose, double _vel_t, double _acc_t, double _j_t, double _vel_r, double _acc_r, double _j_r, Eigen::Matrix<double,6,1> _Fr){
    pose = _pose;
    vel_t = _vel_t;
    acc_t = _acc_t;
    vel_r = _vel_r;
    acc_r = _acc_r;
    jerk_t = _j_t;
    jerk_r = _j_r;
    Fr = _Fr;
  }

};

template<typename T>
struct Trajectory_State{
  T position;
  T velocity;
  T acceleration;
  T jerk;

  Trajectory_State(T _position){
    position = _position;
  }

  Trajectory_State(T _position, T _velocity, T _acceleration, T _jerk){
    position = _position;
    velocity = _velocity;
    acceleration = _acceleration;
    jerk = _jerk;
  }
};

struct MPC_Trajectory_Point {
  Pose pose;
  Eigen::Matrix<double,6,1> velocity;
  Eigen::Matrix<double,6,1> acceleration;
  Eigen::Matrix<double,6,1> Fr;
};


template<typename T>
struct Trajectory_Point {
  T K;
  T D;
  T H;
};


 template<size_t N>
class Trajectory : public KeyListener {
 private:
   int keyValue;
   std::mutex keyMutex;
   int enter_keyValue = 10; // enter
   bool updateKeyFlag = false;
   Trajectory_Mode mode;

 public:
  ruckig::Ruckig<N> otg;
  ruckig::InputParameter<N> input;
  ruckig::OutputParameter<N> output;

   bool arrived;
   // std::array<double, N> distance;

   std::deque<Trajectory_Point<Eigen::Matrix<double,N,1>>> trajectory;

   std::deque<Trajectory_State<Eigen::Matrix<double,N,1>>> points ;
   std::deque<Trajectory_State<Eigen::Matrix<double,N,1>>> points_used;;

   // point
   Trajectory_State<Eigen::Matrix<double,N,1>> point_target;
   Trajectory_State<Eigen::Matrix<double,N,1>> point_now;
   Trajectory_State<Eigen::Matrix<double,N,1>> point_last;


   Eigen::Matrix<double,N,1> default_velocity;
   Eigen::Matrix<double,N,1> default_acceleration;
   Eigen::Matrix<double,N,1> default_jerk;

   double steps_time, horizon_num;

   Trajectory(double _steps_time, double _horizon_num) : point_target(Eigen::Matrix<double,N,1>::Zero()),
  point_now(Eigen::Matrix<double,N,1>::Zero()),
  point_last(Eigen::Matrix<double,N,1>::Zero()), otg(_steps_time)
   {
     steps_time = _steps_time;
     horizon_num = _horizon_num+1;
     arrived = false;
     mode = Trajectory_Mode::stop;

     default_velocity.fill(0.0);
     default_acceleration.fill(0.0);
     default_jerk.fill(0.0);
   }

   void resert()
   {
     points.clear();
     point_target.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
     point_now.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
     point_last.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
     arrived = false;
     mode = Trajectory_Mode::stop;
   }

   void addTrajectory(Eigen::Matrix<double,N,1> _pos, Eigen::Matrix<double,N,1> _vel, Eigen::Matrix<double,N,1> _acc, Eigen::Matrix<double,N,1> _Jerk)
   {
     points.push_back(Trajectory_State(_pos, _vel, _acc , _Jerk));
   }


   void mode_switch(Eigen::Matrix<double,N,1> _pos, Trajectory_Mode _mode){
     //    point_now.pose = _robot_pose;
     point_now = _pos;
     point_last = point_now;
     points_used.clear();
     point_target = point_now;

     point_now.velocity.fill(0);
     point_now.acceleration.fill(0);
     point_now.jerk.fill(0);
     mode = _mode;

     if(mode == Trajectory_Mode::jog || mode == Trajectory_Mode::auto_jog || mode == Trajectory_Mode::pointWay){
       if(points.size()>0){

         points_used.push_back(point_target);

         input.current_position.fill(0);
         input.current_velocityfill(0);
         input.current_accelerationfill(0);

         input.target_position.fill(0);
         input.target_velocity.fill(0);
         input.target_acceleration.fill(0);

         input.max_velocity.assign(default_velocity.data(), default_velocity.data() + default_velocity.size());
         input.max_acceleration.assign(default_acceleration.data(), default_acceleration.data() + default_acceleration.size());
         input.max_jerk.assign(default_jerk.data(), default_jerk.data() + default_jerk.size());
         input.per_dof_synchronization->fill(ruckig::Synchronization::Time);

       }else{

         point_target = _pos;
         mode = Trajectory_Mode::stop;
       }
     }else{
       stop();
     }

     arrived = false;
   }

  void stop(){
     point_now.velocity.fill(0);
     point_now.acceleration.fill(0);
     point_now.jerk.fill(0);
     mode = Trajectory_Mode::stop;
  }


  void update_trajectory() {
    if(trajectory.size() > 0) {
      trajectory.pop_front();
    }

    while(trajectory.size() < horizon_num) {
      trajectory.push_back(getNextPose());
    }
  }


  Trajectory_Point<Eigen::Matrix<double,N,1>> getNextPose()
  {
    point_last = point_now;
    switch(mode){
    case Trajectory_Mode::stop:
      break;

    case Trajectory_Mode::jog:
      case Trajectory_Mode::auto_jog:

      updateRucking();

      if(arrived){
        if(points.size()>0 && getKeyValue() == enter_keyValue){
          points_used.push_back(point_target);
          point_target = points.front();

          input.current_position.assign(point_now.position.data(), point_now.position.data() + point_now.position.size());
          input.current_velocity.assign(point_now.velocity.data(), point_now.velocity.data() + point_now.velocity.size());
          input.current_acceleration.assign(point_now.acceleration.data(), point_now.acceleration.data() + point_now.acceleration.size());

          input.target_position.assign(point_target.position.data(), point_target.position.data() + point_target.position.size());
          input.target_velocity.fill(0);
          input.target_acceleration.fill(0);


          input.max_velocity.assign(point_target.velocity.data(), point_target.velocity.data() + point_target.velocity.size());
          input.max_acceleration.assign(point_target.acceleration.data(), point_target.acceleration.data() + point_target.acceleration.size());
          input.max_jerk.assign(point_target.jerk.data(), point_target.jerk.data() + point_target.jerk.size());

          points.pop_front();

          arrived = false;
        }else if(points.size()<=0){
          stop();
          arrived = false;
        }
      }

      break;

    case Trajectory_Mode::pointWay:
      break;
    default:
      break;
    }

    return point_now;
  }


  int updateRucking() {

    int state = otg.update(input, output);

    if(state == ruckig::Result::Finished) {
      arrived = true;
    }

     point_now.position = Eigen::Map<Eigen::VectorXd>(output.new_position.data(), output.new_position.size());

     point_now.velocity = Eigen::Map<Eigen::VectorXd>(output.new_velocity.data(), output.new_velocity.size());

     point_now.acceleration = Eigen::Map<Eigen::VectorXd>(output.new_acceleration.data(), output.new_acceleration.size());

     output.pass_to_input(input);

    return state;
  }

public:
  void onKeyPress(int key) override {
    // std::cout << "detected key: " << key << std::endl;
    keyValue = key;
    updateKeyFlag = true;
  }

  int getKeyValue()
  {
    int ret;
    keyMutex.lock();
    if(updateKeyFlag == true) {
      ret = keyValue;
      keyValue = -1;
      updateKeyFlag = false;
    }else {
      ret = keyValue;
    }
    keyMutex.unlock();
    return ret;
  }


};



class Cartesian_Trajectory : public KeyListener{
private:
  int keyValue;
  std::mutex keyMutex;
  int enter_keyValue = 10; // enter
  bool updateKeyFlag = false;
  Trajectory_Mode mode;
public:

  ruckig::Ruckig<4> otg;
  ruckig::InputParameter<4> input;
  ruckig::OutputParameter<4> output;

  double maxVel_t = 0.3;
  double maxAcc_t = 1.0;
  double maxJ_t = 30.0;
  double maxF_t = 100.0;
  double maxVel_r = 1.0;
  double maxAcc_r = 3.0;
  double maxJ_r = 50.0;
  double maxF_r = 50.0;

  double defaultVel_t = 0.03;
  double defaultAcc_t = 0.2;
  double defaultJerk_t = 10.0;
  double defaultVel_r = 0.2;
  double defaultAcc_r = 0.5;
  double defaultJerk_r = 30.0;

  double default_dF_t = 100;
  double default_dF_r = 10;
  double default_ddF_t = default_dF_t * 5;
  double default_ddF_r = default_dF_r * 5;
  double default_dddF_t = default_ddF_t * 5;
  double default_dddF_r = default_ddF_r * 5;

  Eigen::Matrix<double,6,1> defaultFr = Eigen::Matrix<double,6,1>::Zero();

  double arrivalVel_t = 0;
  double arrivalVel_r = 0;

  std::deque<Trajectory_Point_State> points;
  std::deque<Trajectory_Point_State> points_used;;
  
  bool point_t_arrived;
  bool point_r_arrived;

  double angle;
  double distance;

  std::deque<MPC_Trajectory_Point> MPC_trajectory;

  // point
  Trajectory_Point_State point_target;
  Trajectory_Point_State point_now;
  Trajectory_Point_State point_last;

  Eigen::Quaternion<double> q_target;
  Eigen::AngleAxis<double> aa_delta;

  double steps_time, horizon_num;
  Eigen::Vector3d vector_t, vector_r, vector_Fr_t, vector_Fr_r;
  double total_distance, total_angle, total_Fr_t, total_Fr_r;
  std::chrono::high_resolution_clock::time_point start = std::chrono::high_resolution_clock::now();

  
  Cartesian_Trajectory(double _steps_time, double _horizon_num) : point_target(Pose(Eigen::Matrix<double,4,4>::Identity())),
  point_now(Pose(Eigen::Matrix<double,4,4>::Identity())),
  point_last(Pose(Eigen::Matrix<double,4,4>::Identity())),
  otg(_steps_time)
  {
    steps_time = _steps_time;
    horizon_num = _horizon_num+1;

    point_t_arrived = false;
    point_r_arrived = false;
    mode = Trajectory_Mode::stop;
    // scanKeyboard_run();
  }


  void resert()
  {
    points.clear();
    point_target.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    point_now.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    point_last.pose = Pose(Eigen::Matrix<double,4,4>::Identity());
    point_t_arrived = false;
    point_r_arrived = false;
    mode = Trajectory_Mode::stop;
  }


  void addTrajectory(Pose _pose)
  {
    points.push_back(Trajectory_Point_State(_pose, defaultVel_t, defaultAcc_t, defaultJerk_t, defaultVel_r, defaultAcc_r, defaultJerk_r, defaultFr));
  }

  
  void addTrajectory(Pose _pose, double _vel_t, double _acc_t, double _J_t, double _vel_r, double _acc_r, double _J_r, Eigen::Matrix<double,6,1> _F_r)
  {
    if(_vel_t > maxVel_t) _vel_t = maxVel_t;
    if(_acc_t > maxAcc_t) _acc_t = maxAcc_t;
    if(_J_t > maxJ_t) _J_t = maxJ_t;
    if(_vel_r > maxVel_r) _vel_r = maxVel_r;
    if(_acc_r > maxAcc_r) _acc_r = maxAcc_r;
    if(_J_r > maxJ_r) _J_r = maxJ_r;
    points.push_back(Trajectory_Point_State(_pose, _vel_t, _acc_t , _J_t, _vel_r, _acc_r, _J_r, _F_r));
  }


  void mode_switch(Pose _robot_pose, Trajectory_Mode _mode){
    //    point_now.pose = _robot_pose;
    point_now.pose.trans() = _robot_pose.trans();
    point_now.pose.rot() = _robot_pose.rot();
    point_last = point_now;
    points_used.clear();
    point_target = point_now;

    point_now.vel_t = 0;
    point_now.vel_r = 0;
    point_now.acc_t = 0;
    point_now.acc_r = 0;
    mode = _mode;
    if(mode == Trajectory_Mode::jog || mode == Trajectory_Mode::auto_jog || mode == Trajectory_Mode::pointWay){
      if(points.size()>0){
        points_used.push_back(point_target);

        input.current_position = {0.0, 0.0, 0.0, 0.0};
        input.current_velocity = {0.0, 0.0, 0.0, 0.0};
        input.current_acceleration = {0.0, 0.0, 0.0, 0.0};

        input.target_position = {0.0, 0.0, 0.0, 0.0};
        input.target_velocity = {0.0, 0.0, 0.0, 0.0};
        input.target_acceleration = {0.0, 0.0, 0.0, 0.0};

        input.max_velocity = {defaultVel_t, defaultVel_r, default_dF_t, default_dF_r};
        input.max_acceleration = {defaultAcc_t, defaultAcc_r, default_ddF_t, default_ddF_r};
        input.max_jerk = {defaultJerk_t, defaultJerk_r, default_dddF_t, default_dddF_r};

        input.per_dof_synchronization = {ruckig::Synchronization::Time, ruckig::Synchronization::Time, ruckig::Synchronization::None, ruckig::Synchronization::None};
        
      }else{
        point_target = _robot_pose;
        mode = Trajectory_Mode::stop;
      }
      q_target = Eigen::Quaternion<double>(point_target.pose.rot());
    }else{
      stop();
    }

    point_t_arrived = false;
    point_r_arrived = false;
  }


  void stop(){
    point_now.vel_t = 0;
    point_now.vel_r = 0;
    point_now.acc_t = 0;
    point_now.acc_r = 0;
    mode = Trajectory_Mode::stop;
  }


  void updateMPCTrajectory() {
    // std::cout << " updateMPCTrajectory updateMPCTrajectory updateMPCTrajectory" <<std::endl;
    // std::cout << " updateMPCTrajectory interval "  << (std::chrono::high_resolution_clock::now() - start).count() / 1000000.0  <<std::endl;
    // start = std::chrono::high_resolution_clock::now();
    if(MPC_trajectory.size() > 0) {
      MPC_trajectory.pop_front();
    }

    while(MPC_trajectory.size() < horizon_num) {
      MPC_trajectory.push_back(getNextPose());
    }
  }


  void updateMPCNowPose(Pose p_now) {
    // std::cout << " updateMPCTrajectory updateMPCTrajectory updateMPCTrajectory" <<std::endl;
    // std::cout << " updateMPCTrajectory interval "  << (std::chrono::high_resolution_clock::now() - start).count() / 1000000.0  <<std::endl;
    // start = std::chrono::high_resolution_clock::now();
    if(MPC_trajectory.size() > 0) {
      MPC_trajectory.pop_front();
    }

    MPC_trajectory.clear();

    MPC_Trajectory_Point point_now;

    point_now.pose = p_now;
    point_now.velocity.setZero();
    point_now.acceleration.setZero();
    point_now.Fr.setZero();

    while(MPC_trajectory.size() < horizon_num) {
      MPC_trajectory.push_back(point_now);
    }
  }


  MPC_Trajectory_Point getNextPose()
  {
    MPC_Trajectory_Point ret;
    point_last = point_now;
    switch(mode){
    case Trajectory_Mode::stop:
      arrivalVel_t = 0;
      arrivalVel_r = 0;
      break;

    case Trajectory_Mode::jog:
      case Trajectory_Mode::auto_jog:
      arrivalVel_t = 0;
      arrivalVel_r = 0;

      updateRucking();

      if(point_t_arrived && point_r_arrived){
        if(getKeyValue() != enter_keyValue && (mode == Trajectory_Mode::jog || points_used.size() <= 1)) {
          break;
        }

        if(points.size()>0){
          points_used.push_back(point_target);
          point_target = points.front();
          q_target = Eigen::Quaternion<double>(point_target.pose.rot());

          vector_t = (point_target.pose.trans() - points_used.back().pose.trans()).normalized();
          total_distance = (point_target.pose.trans() - points_used.back().pose.trans()).norm();

          Eigen::Quaternion<double> q_last = Eigen::Quaternion<double>(points_used.back().pose.rot());
          Eigen::Quaternion<double> q_delta = q_target * q_last.conjugate();
          // Eigen::Matrix<double,3,1> axis = q_delta.coeffs().head(3);
          // axis.normalize();

          q_delta.normalize();

          // 计算 sin(theta/2)
          double s = std::sqrt(1.0 - q_delta.w() * q_delta.w());

          Eigen::Vector3d axiss;
          if (s < 1e-8) {
            // 如果 s 过小，轴方向不确定，默认取 x 轴
            axiss = Eigen::Vector3d(1, 0, 0);
          } else {
            axiss = q_delta.vec() / s;  // q_delta.vec() = [x, y, z]
          }

          axiss.normalize();

          // 旋转角度（单位：弧度）
          double angle = 2.0 * std::acos(q_delta.w());

          if (angle > M_PI) {
            angle = 2 * M_PI - angle;
            axiss = -axiss;
          }else if (angle < - M_PI) {
            angle = - 2 * M_PI - angle;
            axiss = -axiss;
          }

          // 防止 acos 输入超出范围 [-1, 1]
          if (q_delta.w() > 1.0) angle = 0;
          else if (q_delta.w() < -1.0) angle = M_PI;


          // vector_r = axis;
          // total_angle = q_target.angularDistance(q_last);
          vector_r = axiss;
          total_angle = angle;

          total_Fr_t = point_target.Fr.head(3).norm();
          total_Fr_r = point_target.Fr.tail(3).norm();

          // std::cout << "point_target  " << point_target.pose.trans() << std::endl;
          // std::cout << "total_angle  " << total_angle  << std::endl;
          // std::cout << "vector_r  " << vector_r.transpose()  << std::endl;
          // std::cout << "angle " << angle << std::endl;
          // std::cout << "axiss " << axiss << std::endl;

          vector_Fr_t = point_target.Fr.head(3).normalized();
          vector_Fr_r = point_target.Fr.tail(3).normalized();

          input.current_position = {0.0, 0.0, 0.0, 0.0};
          input.current_velocity = {0.0, 0.0, 0.0, 0.0};
          input.current_acceleration = {0.0, 0.0, 0.0, 0.0};

          input.target_position = {total_distance, total_angle, total_Fr_t, total_Fr_r};
          input.target_velocity = {0.0, 0.0, 0.0, 0.0};
          input.target_acceleration = {0.0, 0.0, 0.0, 0.0};

          input.max_velocity = {point_target.vel_t, point_target.vel_r, default_dF_t, default_dF_r};
          input.max_acceleration = {point_target.acc_t, point_target.acc_r, default_ddF_t, default_ddF_r};
          input.max_jerk = {point_target.jerk_t, point_target.jerk_r, default_dddF_t, default_dddF_r};

          points.pop_front();
          point_t_arrived = false;
          point_r_arrived = false;
        }else if(points.size()<=0){
          // stop();
          // point_t_arrived = false;
          // point_r_arrived = false;
        }
      }

      break;

    case Trajectory_Mode::pointWay:
      break;
    default:
      break;
    }

    ret.pose = point_now.pose;
    ret.velocity.head(3) = point_now.vel_t * vector_t;
    ret.velocity.tail(3) = point_now.vel_r * vector_r;
    ret.acceleration.head(3) = point_now.acc_t * vector_t;
    ret.acceleration.tail(3) = point_now.acc_r * vector_r;
    ret.Fr = point_now.Fr;

    return ret;
  }

  
  int updateRucking() {

    int state = otg.update(input, output);

    if(state == ruckig::Result::Finished) {
      point_t_arrived = true;
      point_r_arrived = true;
    }

    point_now.pose.trans() = output.new_position[0] * vector_t + points_used.back().pose.trans();

    aa_delta.axis() = vector_r;
    aa_delta.angle() = output.new_position[1];
    point_now.pose.rot() = aa_delta.matrix() * points_used.back().pose.rot();

    point_now.vel_t = output.new_velocity[0];
    point_now.vel_r = output.new_velocity[1];

    point_now.acc_t = output.new_acceleration[0];
    point_now.acc_r = output.new_acceleration[1];

    point_now.Fr.head(3) = output.new_position[2] * vector_Fr_t;
    point_now.Fr.tail(3) = output.new_position[3] * vector_Fr_r;

    output.pass_to_input(input);

    return state;
  }


  void onKeyPress(int key) override {
    std::cout << "detected key: " << key << std::endl;
    keyValue = key;
    updateKeyFlag = true;
  }

  void simEnterKeyPress() {
    std::cout << "sim enter key: " << enter_keyValue << std::endl;
    keyMutex.lock();
    keyValue = enter_keyValue;
    updateKeyFlag = true;
    keyMutex.unlock();
  }

  int getKeyValue()
  {
    int ret;
    keyMutex.lock();
    if(updateKeyFlag == true) {
      ret = keyValue;
      keyValue = -1;
      updateKeyFlag = false;
    }else {
      ret = keyValue;
    }
    keyMutex.unlock();
    return ret;
  }

  Trajectory_Mode get_mode() {
    return mode;
  }

  bool isFinished() const {
    // 如果是停止模式，认为已完成
    if (mode == Trajectory_Mode::stop) {
      return true;
    }

    // 如果是 jog 或 auto_jog 模式，检查是否所有点都已执行完
    if (mode == Trajectory_Mode::jog || mode == Trajectory_Mode::auto_jog) {
      return (point_t_arrived && point_r_arrived && points.empty());
    }

    return false;
  }


};

#endif //MPIC_TRAJECTORY
