#ifndef POSE_H
#define POSE_H
// #include <pinocchio/algorithm/frames.hpp>
// #include <pinocchio/spatial/se3-tpl.hpp>

#include <eigen3/Eigen/Dense>
#include <math.h>
#include <iostream>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <eigen3/Eigen/Geometry>


struct Pose{
private:
  Eigen::Matrix<double, 3, 1> translation_;
  Eigen::Matrix<double, 3, 3> rotation_;
public:
  Pose()
  {
    translation_.setZero();
    rotation_.setIdentity();
  }

  Pose(Eigen::Matrix<double, 3, 3> _rotation, Eigen::Matrix<double, 3, 1> _translation)
  {
    translation_ = _translation;
    rotation_ = _rotation;
  }

  Pose(const Eigen::Matrix<double, 4, 4>& T)
  {
    translation_ = T.topRightCorner(3,1);
    rotation_ = T.topLeftCorner(3,3);
  }

  void operator = (const Eigen::Matrix<double, 6, 1> position_rpy)
  {
    translation_ = position_rpy.head(3);
    rotation_ = Eigen::AngleAxisd(position_rpy[5], Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(position_rpy[4], Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(position_rpy[3], Eigen::Vector3d::UnitX());
  }

  template <class MatT = Eigen::MatrixBase<double>>
  void operator = (MatT position_T)
  {
    rotation_ = position_T.block(0, 0, 3, 3 );
    translation_ = position_T.block(0, 3, 3, 1);
  }

  void operator = (Pose position_T)
  {
    translation_ = position_T.trans();
    rotation_ = position_T.rot();
  }

//  void operator = (pinocchio::SE3Tpl<double,0> pose)
//  {
//     rotation_ = pose.rotation();
//     translation_ = pose.translation();
//  }

  // void operator = (pinocchio::FrameTpl<double,0>::SE3 pose)
  // {
  //    rotation_ = pose.rotation();
  //    translation_ = pose.translation();
  // }

  double operator [] (const int n)
  {
    return translation_[n];
  }

  inline const Eigen::Matrix<double, 3, 1>& translation() const
  {
    return translation_;
  }

  inline Eigen::Matrix<double, 3, 1>& translation()
  {
    return translation_;
  }

  inline const Eigen::Matrix<double, 3, 3>& rotation() const
  {
    return rotation_;
  }

  inline Eigen::Matrix<double, 3, 3>& rotation()
  {
    return rotation_;
  }

  inline const Eigen::Matrix<double, 3, 1>& trans() const
  {
    return translation_;
  }

  inline Eigen::Matrix<double, 3, 1>& trans()
  {
    return translation_;
  }

  inline const Eigen::Matrix<double, 3, 3>& rot() const
  {
    return rotation_;
  }

  inline Eigen::Matrix<double, 3, 3>& rot()
  {
    return rotation_;
  }

  Eigen::Matrix<double,6,1> operator - (const Pose _position)
  {
    Eigen::Matrix<double, 6, 1> pose_diff;
    // Eigen::Quaterniond quaternion_this(rotation_);
    // Eigen::Quaterniond quaternion_other(_position.rotation());
    //    Eigen::Quaterniond quaternionError = quaternion_this * quaternion_other.conjugate();
    //    Eigen::Quaterniond quaternionError = quaternion_other  * quaternion_this.inverse();

    Eigen::Quaterniond quaternionError(rotation_ * _position.rotation().transpose());
    //    std::cout << "quaternionError  " << quaternionError.coeffs() << std::endl;

    //    pose_diff.rotation() = quaternionError.matrix();
    //    pose_diff.translation() = this->translation() - _position.translation();

    Eigen::Matrix<double,3,1> postureError;
    double angleError = std::acos(quaternionError.w());
    postureError << quaternionError.x(), quaternionError.y(), quaternionError.z();
    //    std::cout << "angleError " << angleError << std::endl;
    if(angleError > 1e-8)
    {
      postureError = postureError.array() * 2 * angleError / sin(angleError);
    }
    pose_diff.head(3) = this->translation() - _position.translation();
    pose_diff.tail(3) << postureError;
    return pose_diff;
  }

  Pose operator + (const Eigen::Matrix<double, 6, 1> poseError)
  {
    Pose targetPosition;
    Eigen::AngleAxis<double> rotError;
    rotError.angle() = poseError.tail(3).norm();
    if(rotError.angle() != 0.0){
      rotError.axis() = poseError.tail(3) / poseError.tail(3).norm();
    }else{
      rotError.axis() = {0,0,1};
    }
    targetPosition.translation() = poseError.head(3) + translation_;
    targetPosition.rotation() = rotError.matrix() * rotation_;
    return targetPosition;
  }

  Eigen::Matrix<double, 3, 1> operator * (const Eigen::Matrix<double, 3, 1> position)
  {
    return rotation_ * position + translation_;
  }

  Pose operator * (Pose pose)
  {
    return Pose(this->T() * pose.T());
  }

  Pose operator * (const Eigen::Matrix<double, 4, 4> position)
  {
    return Pose(this->T() * position);
  }


  Eigen::Matrix<double, 4, 4> T()
  {
    Eigen::Matrix<double, 4, 4> T_ = Eigen::MatrixXd::Identity(4, 4);
    T_.block(0, 0, 3, 3) = rotation_;
    T_.block(0, 3, 3, 1) = translation_;
    return T_;
  }

  Eigen::Matrix<double, 4, 4> inverse_T()
  {
    Eigen::Matrix<double, 4, 4> T_inverse_ = Eigen::MatrixXd::Identity(4, 4);
    T_inverse_.block(0, 0, 3, 3) = rotation_.transpose();
    T_inverse_.block(0, 3, 3, 1) = -rotation_.transpose() * translation_;
    return T_inverse_.matrix();
  }

  Pose inverse(){
    Pose poseInverse;
    poseInverse.rotation() = rotation_.transpose();
    poseInverse.translation() = -rotation_.transpose() * translation_;
    return poseInverse;
  }

  Eigen::Matrix<double, 6, 1> position_rpy()
  {
    Eigen::Matrix<double, 6, 1> position_RPY;
    Eigen::Vector3d eulerZYX = rotation_.eulerAngles(2, 1 ,0);
    position_RPY.head(3) = translation_;
    position_RPY[3] = eulerZYX[2];
    position_RPY[4] = eulerZYX[1];
    position_RPY[5] = eulerZYX[0];
    return position_RPY;
  }

  Eigen::Matrix<double, 3, 1> rpy()
  {
    Eigen::Matrix<double, 3, 1> ret;
    Eigen::Vector3d eulerZYX = rotation_.eulerAngles(2, 1 ,0);
    ret[0] = eulerZYX[2];
    ret[1] = eulerZYX[1];
    ret[2] = eulerZYX[0];
    return ret;
  }

//  Point<double,3> getPoint()
//  {
//    Point<double,3> point(translation_);
//    return point;
//  }

  friend std::ostream& operator<< (std::ostream& out, const Pose& args)
  {
    out << "trans: " << args.translation_.transpose() << "\n";
    out << "rot:\n" << args.rotation_ ;
    return out;
  }
};

#endif //POSE_H
