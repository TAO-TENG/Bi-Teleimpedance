#ifndef ROBOT_JOINT_LIMIT_H
#define ROBOT_JOINT_LIMIT_H
#include <unistd.h>
#include <iostream>
#include <Eigen/Dense>
#include <Eigen/Dense>

template<size_t N>
struct Joint_Limit_Param{
  Eigen::Matrix<double,N,1> min_position;
  Eigen::Matrix<double,N,1> max_position;
  Eigen::Matrix<double,N,1> velocity;
  Eigen::Matrix<double,N,1> torque;
  Eigen::Matrix<double,N,1> k_position;
  Eigen::Matrix<double,N,1> k_velocity;
  Eigen::Matrix<double,N,1> k_torque;
  Eigen::Matrix<double,N,1> safety_percentage;
};

template<size_t N>
class Joint_Limit{
public:
  Joint_Limit_Param<N> JLP;
  Eigen::Matrix<double,N,1> _actual_pos;
  Eigen::Matrix<double,N,1> _actual_vel;
  Eigen::Matrix<double,N,1> _actual_torque;
  Eigen::Matrix<double,N,1> _limited_torque;
  Eigen::Matrix<double,N,1> _limited_torque_prev;
  double _duration;

  bool has_position_limits = true;
  bool has_velocity_limits = true;
  bool has_torque_limits = true;

//  bool position_limits_active = false;
//  bool torque_limits_active = false;

  Joint_Limit(){
    _limited_torque.setZero();
    _actual_torque.setZero();
    _limited_torque_prev.setZero();
  }
  bool loadYaml(){

    return false;
  }

  void setJointStates( Eigen::Matrix<double,N,1> actual_pos,  Eigen::Matrix<double,N,1> actual_vel){
    _actual_pos = actual_pos;
    _actual_vel = actual_vel;
  }

  Eigen::Matrix<double,N,1> enforceLimits( Eigen::Matrix<double,N,1> torque_command,  Eigen::Matrix<double,N,1> actual_pos,  Eigen::Matrix<double,N,1> actual_vel, double duration_){
    setJointStates(actual_pos, actual_vel);
    return enforceLimits(torque_command, duration_);
  }

  Eigen::Matrix<double,N,1> enforceLimits(Eigen::Matrix<double,N,1> torque_command, double duration_){
    // Velocity bounds
    _actual_torque = torque_command;
    _limited_torque_prev = _limited_torque;
    _duration = duration_;
    Eigen::Matrix<double,N,1> soft_min_vel;
    Eigen::Matrix<double,N,1> soft_max_vel;
    // torque bounds
    Eigen::Matrix<double,N,1> soft_min_torque;
    Eigen::Matrix<double,N,1> soft_max_torque;

    if (has_position_limits)
    {
       //Velocity bounds depend on the velocity limit and the proximity to the position limit
      soft_min_vel  = saturate(-JLP.k_position.cwiseProduct((_actual_pos - JLP.safety_percentage.cwiseProduct(JLP.min_position))), -JLP.velocity, JLP.velocity);

      soft_max_vel = saturate(-JLP.k_position.cwiseProduct((_actual_pos - JLP.safety_percentage.cwiseProduct(JLP.max_position))), -JLP.velocity, JLP.velocity);
    }else{
      // No position limits, eg. continuous joints
      soft_min_vel = -JLP.velocity;
      soft_max_vel =  JLP.velocity;
    }

    if (has_velocity_limits)
    {
       //Effort bounds depend on the velocity and effort bounds
      soft_min_torque = saturate(-JLP.k_velocity.cwiseProduct((_actual_vel - soft_min_vel)), -JLP.torque, JLP.torque);

      soft_max_torque = saturate(-JLP.k_velocity.cwiseProduct((_actual_vel - soft_max_vel)), -JLP.torque, JLP.torque);
    }else{
      soft_min_torque = -JLP.torque;
      soft_max_torque =  JLP.torque;
    }

    Eigen::Matrix<double,N,1> min_torque;
    Eigen::Matrix<double,N,1> max_torque;
    if(has_torque_limits)
    {
      min_torque = _limited_torque_prev - _duration * JLP.k_torque;
      soft_min_torque = saturate(min_torque, soft_min_torque, soft_max_torque);

      max_torque = _limited_torque_prev + _duration * JLP.k_torque;
      soft_max_torque = saturate(max_torque, soft_min_torque, soft_max_torque);

    }
    _limited_torque = saturate(_actual_torque, soft_min_torque, soft_max_torque);
    // Saturate effort command according to bounds

    // std::cout << "JLP.k_position\n" << JLP.k_position.transpose() << std::endl;
    // std::cout << "_actual_pos\n" << _actual_pos.transpose() << std::endl;
    // std::cout << "JLP.max_position\n" << JLP.max_position.transpose() << std::endl;
    // std::cout << "JLP.safety_percentage\n" << JLP.safety_percentage.transpose() << std::endl;
    // std::cout << "JLP.velocity\n" << JLP.velocity.transpose() << std::endl;
    // std::cout << "JLP.torque\n" << JLP.torque.transpose() << std::endl;
    // std::cout << "JLP.k_velocity\n" << JLP.k_velocity.transpose() << std::endl;
    //
    //
    // std::cout << "soft_min_vel\n" << soft_min_vel.transpose() << std::endl;
    // std::cout << "soft_max_vel\n" << soft_max_vel.transpose() << std::endl;
    // std::cout << "soft_min_torque\n" << soft_min_torque.transpose() << std::endl;
    // std::cout << "soft_max_torque\n" << soft_max_torque.transpose() << std::endl;
    // std::cout << "min_torque\n" << min_torque.transpose() << std::endl;
    // std::cout << "max_torque\n" << max_torque.transpose() << std::endl;
    // std::cout << "_duration\n" << _duration << std::endl;
    // std::cout << "JLP.k_torque\n" << JLP.k_torque.transpose() << std::endl;
    // std::cout << "_limited_torque\n" << _limited_torque.transpose() << std::endl;

    return _limited_torque;
  }

  Eigen::Matrix<double,N,1> saturate( Eigen::Matrix<double,N,1> val,  Eigen::Matrix<double,N,1> min_val,  Eigen::Matrix<double,N,1> max_val)
  {
    Eigen::Matrix<double,N,1> ret;
    for (int i = 0; i < N; ++i) {
      ret[i] = std::min(std::max(val[i], min_val[i]), max_val[i]);
    }
    return ret;
  }

public:
};

#endif //ROBOT_JOINT_LIMIT_H
