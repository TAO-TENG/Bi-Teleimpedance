#ifndef ROBOT_STATE_H
#define ROBOT_STATE_H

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

#define MAX(a,b) (((a)-(b)<=0)?(b):(a))
#define MIN(a,b) (((a)-(b)<=0)?(a):(b))


template<size_t N>
class State{
public:
  Eigen::Matrix<double, N, 1> position;
  Eigen::Matrix<double, N, 1> vel;
  Eigen::Matrix<double, N, 1> acc;
  Eigen::Matrix<double, N, 1> force;
//  typedef double Scalar;
//  enum {
//    Rows = N,
//  };

  State()
  {
    position.setZero();
    vel.setZero();
    acc.setZero();
    force.setZero();
  }

  template<size_t S, size_t E = S>
  State<E-S+1> block(){
    State<E-S+1> ret;
    ret.position = position.block(S,0,E-S+1,1);
    ret.vel = vel.block(S,0,E-S+1,1);
    ret.acc = acc.block(S,0,E-S+1,1);
    ret.force = force.block(S,0,E-S+1,1);
    return ret;
  }
};


class State_Cartesian : public State<6>{
  public:
  Pose position;
  Eigen::Matrix<double, 3, 1> freeAxis;
  //  Eigen::Matrix<double, 3 * 2, 1> vel;
  //  Eigen::Matrix<double, 3 * 2, 1> acc;
  //  Eigen::Matrix<double, 3 * 2, 1> innerForce;
  //  Eigen::Matrix<double, 3 * 2, 1> force;

  State_Cartesian(){
    freeAxis << 0,0,1;
  }

  State<3> stateTranslation(){
    State<3> ret;
    ret.acc = this->acc.block(0,0,3,1);
    ret.vel = this->vel.block(0,0,3,1);
    ret.position = this->position.translation();
    ret.force = this->force.block(0,0,3,1);
    return ret;
  }

  State<3> stateRotation(){
    State<3> ret;
    ret.acc = this->acc.block(3,0,3,1);
    ret.vel = this->vel.block(3,0,3,1);
    ret.position = this->position.rpy();
    ret.force = this->force.block(3,0,3,1);
    return ret;
  }

  Eigen::Matrix<double, 3, 1> getFreeAxis_w()
  {
    //    std::cout << "rotation" << position.rotation() << std::endl;
    //    std::cout << "freeAxis" << freeAxis.transpose() << std::endl;
    return position.rotation() * freeAxis;
  }

  void setPosition_freeAxis(Eigen::Matrix<double, 3, 1> p, Eigen::Matrix<double, 3, 1> freeAxis_w ,Eigen::Matrix<double, 3, 1> freeAxis_this)
  {
    static_assert( 3 == 3, "   class position<D>  function < setposition >  Point<double,3> , Direction<double,3>  ,Direction<double,3>  Error < D != 3 >\n");
    Eigen::AngleAxis<double> angleAxis;
    angleAxis.angle() = std::acos(freeAxis_this.dot(freeAxis_w));
    Eigen::Matrix<double,3,1> rotAxis = freeAxis_w.cross(freeAxis_this);
    rotAxis.normalize();
    angleAxis.axis() = rotAxis;
    position.translation() = p;
    position.rotation() = angleAxis.matrix();
  }

  Eigen::Matrix<double,6,1> translationVelocity(Eigen::Matrix<double,6,1> vel_origin, Eigen::Matrix<double,3,1> translation_target_origin)
  {
    Eigen::Matrix<double,6,1> vel_target = vel_origin;
    Eigen::Matrix<double,3,3> velRot_origin_skewSymmetricMatrix;
    velRot_origin_skewSymmetricMatrix << 0, -vel_origin(5), vel_origin(4),
        vel_origin(5), 0 , -vel_origin(3),
        -vel_origin(4), vel_origin(3), 0;

    vel_target.head(3) = vel_target.head(3) + velRot_origin_skewSymmetricMatrix * translation_target_origin;
    return vel_target;
  }

  Eigen::Matrix<double,6,1> translationAcceleration(Eigen::Matrix<double,6,1> acc_origin, Eigen::Matrix<double,3,1> translation_target_origin)
  {
    Eigen::Matrix<double,6,1> acc_target = acc_origin;
    Eigen::Matrix<double,3,3> accRot_origin_skewSymmetricMatrix;
    accRot_origin_skewSymmetricMatrix << 0, -acc_origin(5), acc_origin(4),
        acc_origin(5), 0 , -acc_origin(3),
        -acc_origin(4), acc_origin(3), 0;

    acc_target.head(3) = acc_target.head(3) + accRot_origin_skewSymmetricMatrix * translation_target_origin;
    return acc_target;
  }

  Eigen::Matrix<double,6,1> translationForce(Eigen::Matrix<double,6,1> force_origin, Eigen::Matrix<double,3,1> translation_target_origin)
  {
    Eigen::Matrix<double,6,1> force_target = force_origin;
    Eigen::Matrix<double,3,3> torque_origin_skewSymmetricMatrix;
    torque_origin_skewSymmetricMatrix << 0, force_origin(2), -force_origin(1),
        -force_origin(2), 0 , force_origin(0),
        force_origin(1), -force_origin(0), 0;
    force_target.tail(3) = force_target.tail(3) - torque_origin_skewSymmetricMatrix * translation_target_origin;
    return force_target;
  }

  inline Eigen::Matrix<double,6,1> rotVelocity(Eigen::Matrix<double,6,1> vel_origin, Eigen::Matrix<double,3,3> rot_target_origin)
  {
    Eigen::Matrix<double,6,1> vel_target;
    vel_target.head(3) = rot_target_origin * vel_origin.head(3);
    vel_target.tail(3) = rot_target_origin * vel_origin.tail(3);
    return vel_target;
  }

  inline Eigen::Matrix<double,6,1> rotAcceleration(Eigen::Matrix<double,6,1> acc_origin, Eigen::Matrix<double,3,3> rot_target_origin)
  {
    Eigen::Matrix<double,6,1> vel_target;
    vel_target.head(3) = rot_target_origin * acc_origin.head(3);
    vel_target.tail(3) = rot_target_origin * acc_origin.tail(3);
    return vel_target;
  }

  inline Eigen::Matrix<double,6,1> rotForce(Eigen::Matrix<double,6,1> force_origin, Eigen::Matrix<double,3,3> rot_target_origin)
  {
    Eigen::Matrix<double,6,1> force_target;
    force_target.head(3) = rot_target_origin * force_origin.head(3);
    force_target.tail(3) = rot_target_origin * force_origin.tail(3);
    return force_target;
  }
};


template<size_t N>
class State_Joint : public State<N>{

public:
  //  Eigen::Matrix<double, N, 1> position;
  //  Eigen::Matrix<double, N, 1> vel;
  //  Eigen::Matrix<double, N, 1> acc;
  //  Eigen::Matrix<double, N, 1> force;
  Eigen::Matrix<double, N, 1> innerEffort;

};


template<typename T>
struct Limit{
  T lower;
  T upper;

  void set(T _lower,T _upper){
    lower = _lower;
    upper = _upper;
  }

  bool isActive(T input){
    if(input > upper || input < lower) return true;
    else return false;
  }

  friend std::ostream& operator<< (std::ostream& out, const Limit<T>& _limit)
  {
    return out << "  { lower: < " << _limit.lower
               << " > , upper: < " << _limit.upper << " > }  ";
  }
};


template<size_t N>
struct Limit<State<N>>{
  State<N> lower;
  State<N> upper;

  template<size_t S, size_t E = S>
  Limit<State<E-S+1>> block(){
    Limit<State<E-S+1>> ret;
    ret.lower = lower.template block<S, E>();
    ret.upper = upper.template block<S, E>();
    return ret;
  }
};





#endif //ROBOT_STATE_H
