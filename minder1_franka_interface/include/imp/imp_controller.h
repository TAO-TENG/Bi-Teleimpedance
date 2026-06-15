#ifndef IMP_CONTROLLER_H
#define IMP_CONTROLLER_H

#include <Eigen/Dense>
#include <math.h>
#include <iostream>
#include <assert.h>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <Eigen/Dense>
#include <Eigen/Geometry>
//#include "iiwa_driver/common_tools.h"
#include "robot_kit/robot_state.h"


struct Impedance_Parameters{
  double K;
  double D;
  double H;

  inline void setHDK(double _H, double _D, double _K){
    K = _K;
    D = _D;
    H = _H;
  }

};


template<size_t N>
class Impedance{
protected:
  Eigen::Matrix<double,N,1> K_;
  Eigen::Matrix<double,N,1> D_;
  Eigen::Matrix<double,N,1> H_;
public:

  Impedance()
  {
    K_ = D_ = H_ = Eigen::Matrix<double,N,1>::Zero();
  }

  template<size_t S, size_t E = S>
  inline void setK(double _K){
    K_.segment(S,E-S+1).fill(_K);
  }

  template<size_t S, size_t E = S>
  inline void setD(double _D){
    D_.segment(S,E-S+1).fill(_D);
  }

  template<size_t S, size_t E = S>
  inline void setH(double _H){
    H_.segment(S,E-S+1).fill(_H);
  }

  template<size_t S, size_t E = S>
  inline void setHDK(double _H, double _D, double _K){
    setK<S,E>(_K);
    setD<S,E>(_D);
    setH<S,E>(_H);
  }

  template<size_t S, size_t E = S>
  inline void setHDK(Impedance_Parameters impP){
    setK<S,E>(impP.K);
    setD<S,E>(impP.D);
    setH<S,E>(impP.H);
  }

  inline const Eigen::Matrix<double, N, 1>& K() const
  {
    return K_;
  }

  inline Eigen::Matrix<double, N, 1>& K()
  {
    return K_;
  }

  inline const Eigen::Matrix<double, N, 1>& D() const
  {
    return D_;
  }

  inline Eigen::Matrix<double, N, 1>& D()
  {
    return D_;
  }

  inline const Eigen::Matrix<double, N, 1>& H() const
  {
    return H_;
  }

  inline Eigen::Matrix<double, N, 1>& H()
  {
    return H_;
  }

  inline Eigen::Matrix<double, N, N> HMatrix() {
    return H_.asDiagonal().toDenseMatrix();
  }

  // 返回对角元素的倒数（向量形式）
  inline Eigen::Matrix<double, N, 1> HInverse() {
    return H_.cwiseInverse();
  }

  // 返回对角矩阵的逆（N×N 矩阵形式）
  inline Eigen::Matrix<double, N, N> HInverseMatrix() {
    return H_.cwiseInverse().asDiagonal().toDenseMatrix();
  }

  template<size_t S, size_t E = S>
  Impedance<E-S+1> block(){
    Impedance<E-S+1> ret;
    ret.M() = H_.block(S,0,E-S+1,1);
    ret.B() = D_.block(S,0,E-S+1,1);
    ret.K() = K_.block(S,0,E-S+1,1);
    return ret;
  }

  template <class state>
  Eigen::Matrix<double, 6, 1> estimateActForce(state* desiredState, state* actualState)
  {
    //     std::cout << "pos error " << (desiredState->position - actualState->position).transpose() << std::endl;
    return ((actualState->position - desiredState->position).array() * K_.array() +
            (actualState->vel - desiredState->vel).array() * D_.array() +
            (actualState->acc - desiredState->acc).array() * H_.array()).matrix() + desiredState->force;
  }

  template <class state>
  Eigen::Matrix<double, 6, 1> estimateActForce(state* desiredState, state* actualState, Eigen::Matrix<double, N, 1> substitutionAcc)
  {
    //     std::cout << "pos error " << (desiredState->position - actualState->position).transpose() << std::endl;
    return ((actualState->position - desiredState->position).array() * K_.array() +
            (actualState->vel - desiredState->vel).array() * D_.array() +
            (substitutionAcc - desiredState->acc).array() * H_.array()).matrix() + desiredState->force;
  }

  template <class state>
  Pose steadyPosition(state* actualState, state* desiredState)
  {
    Pose steadyPosition;
    Eigen::Matrix<double, N, 1> poseError = actualState->force.cwiseQuotient(K_).matrix();
    //        Eigen::AngleAxis<double> rotError;
    //              rotError.angle() = positionError.tail(3).norm();
    //              if(rotError.angle() != 0.0)
    //              {
    //                rotError.axis() = positionError.tail(3) / positionError.tail(3).norm();
    //              }else {
    //                rotError.axis() = {0,0,1};
    //              }
    //            steadyPosition.translation() = positionError.head(D/2) + targetState->position.translation();
    //            steadyPosition.rotation() = rotError.matrix() * targetState->position.rotation();
    return desiredState->position + poseError;
  }

  template <class state>
  Eigen::Matrix<double, N, 1> estimateActAcc(state* desiredState, state* actualState)
  {
    return desiredState->acc +
        (((actualState->force - desiredState->force).array() -
          (actualState->position - desiredState->position).array() * Impedance<N>::K_.array() -
          (actualState->vel - desiredState->vel).array() * Impedance<N>::D_.array()) / Impedance<N>::H_.array()).matrix();
  }

  template <class state>
  Eigen::Matrix<double, N, 1> KDForce(state* desiredState, state* actualState)
  {
    return (-(actualState->position - desiredState->position).array() * Impedance<N>::K_.array()
             -(actualState->vel - desiredState->vel).array() * Impedance<N>::D_.array()).matrix();
  }

  template <class state>
  Eigen::Matrix<double, N, 1> estimateActAcc(state* desiredState, state* actualState, Eigen::Matrix<double, N, 1> SubstitutionFa)
  {
    return desiredState->acc +
        (((SubstitutionFa - desiredState->force).array() -
          (actualState->position - desiredState->position).array() * Impedance<N>::K_.array() -
          (actualState->vel - desiredState->vel).array() * Impedance<N>::D_.array()) / Impedance<N>::H_.array()).matrix();
  }

  template <class state>
  Eigen::Matrix<double,N,4> estimateActAccSubentry(state* desiredState, state* actualState, Eigen::Matrix<double, N, 1> SubstitutionFa)
  {
    Eigen::Matrix<double,N,4> ret;
    ret.col(0) = -(actualState->position - desiredState->position).array() * Impedance<N>::K_.array() / Impedance<N>::H_.array();
    ret.col(1) = -(actualState->vel - desiredState->vel).array() * Impedance<N>::D_.array() / Impedance<N>::H_.array();
    ret.col(2) = (SubstitutionFa - desiredState->force).array() / Impedance<N>::H_.array();
    ret.col(3) = desiredState->acc;
    return ret;
  }

  //actual - desired
  template <class Error_Type = Eigen::Matrix<double,N,1>>
  Error_Type estimateAccError(const Error_Type pose, const Error_Type vel, const Error_Type F)
  {
    return ((F.array() -
             pose.array() * Impedance<N>::K_.array() -
             vel.array() * Impedance<N>::D_.array()) / Impedance<N>::H_.array()).matrix();
  }

  template<size_t D = 0>
  double estimateAccErrorSDOF(const double pose, const double vel, const double F)
  {
    return ((F - pose * Impedance<N>::K_[D] -
             vel * Impedance<N>::D_[D]) / Impedance<N>::H_[D]);
  }

  double estimateAccErrorSDOF(const long D, const double pose, const double vel, const double F)
  {
    return ((F - pose * Impedance<N>::K_[D] -
             vel * Impedance<N>::D_[D]) / Impedance<N>::H_[D]);
  }

  template<size_t D = 0>
  Eigen::Matrix<double,3,1> estimateAccErrorSdofSubentry(const double pose, const double vel, const double F)
  {
    Eigen::Matrix<double,3,1> ret;
    ret[0] = -pose * Impedance<N>::K_[D] / Impedance<N>::H_[D];
    ret[1] = -vel * Impedance<N>::D_[D] / Impedance<N>::H_[D];
    ret[2] = F / Impedance<N>::H_[D];
    return ret;
  }

  Eigen::Matrix<double,3,1>  estimateAccErrorSdofSubentry(const long D, const double pose, const double vel, const double F)
  {
    Eigen::Matrix<double,3,1> ret;
    ret[0] = -pose * Impedance<N>::K_[D] / Impedance<N>::H_[D];
    ret[1] = -vel * Impedance<N>::D_[D] / Impedance<N>::H_[D];
    ret[2] = F / Impedance<N>::H_[D];
    return ret;
  }

  friend std::ostream& operator << (std::ostream& out, const Impedance<N>& args)
  {
    out << "\n  K:\n" << args.K_.transpose() << "\n";
    out << "  D:\n" << args.D_.transpose() << "\n";
    out << "  H:\n" << args.H_.transpose() << "\n";
    return out;
  }
};


template<size_t N>
class Admittance: public Impedance<N>{
public:
  Eigen::Matrix<double,N,1> virtualFriction;
  Admittance()
  {
    virtualFriction = Impedance<N>::K_ = Impedance<N>::D_ = Eigen::Matrix<double,N,1>::Zero();
    Impedance<N>::H_ = Eigen::Matrix<double,N,1>::Identity() * std::numeric_limits<double>::max();
  }

  template<size_t S, size_t E = S>
  Admittance<E-S+1> block(){
    Admittance<E-S+1> ret;
    ret.H() = Impedance<N>::H_.block(S,0,E-S+1,1);
    ret.D() = Impedance<N>::D_.block(S,0,E-S+1,1);
    ret.K() = Impedance<N>::K_.block(S,0,E-S+1,1);
    ret.virtualFriction = this->virtualFriction.block(S,0,E-S+1,1);

    return ret;
  }

  template<size_t S, size_t E = S>
  inline void setvirtualFriction(double _virtualFriction)
  {
    for (size_t i = S; i <= E; i++) {
      virtualFriction(i,0) = _virtualFriction;
    }
  }

  inline void setvirtualFriction(Eigen::Matrix<double,N,1> _virtualFriction)
  {
    virtualFriction = _virtualFriction;
  }

  Eigen::Matrix<double, N, 1> overlayVirtualFriction(Eigen::Matrix<double,N,1> force)
  {
    Eigen::Matrix<double, N, 1> retforce;
    for (int i=0;i < N;i++){
      if(force[i] > virtualFriction[i])
      {
        retforce[i] = force[i] - virtualFriction[i];
      }else if(force[i] < -virtualFriction[i])
      {
        retforce[i] = force[i] + virtualFriction[i];
      }else{
        retforce[i] = 0;
      }
    }
    return retforce;
  }

  template <class state>
  Eigen::Matrix<double, N, 1> outputAcc(state* desiredState, state* actualState)
  {
    return desiredState->acc +
        (((actualState->force - desiredState->force).array() -
          (actualState->position - desiredState->position).array() * Impedance<N>::K_.array() -
          (actualState->vel - desiredState->vel).array() * Impedance<N>::D_.array()) / Impedance<N>::H_.array()).matrix();
  }

  //act - des
  template<typename M = Eigen::Matrix<double, N, 1>>
  M outputAcc(M FError, M accDesired, M velError, M poseError)
  {
    return accDesired + ((FError.array() - Impedance<N>::D_.array() * velError.array() - poseError.array() * Impedance<N>::K_.array()) / Impedance<N>::H_.array()).matrix();
  }

  template <class state>
  Eigen::Matrix<double, 6, 1> outputVel(state* desiredState, state* actualState, double ctrlPeriod)
  {
    return actualState->vel + (outputAcc(desiredState, actualState).array() * ctrlPeriod).matrix();
  }

  template <class state>
  Pose outputPose(state* desiredState, state* actualState, double ctrlPeriod)
  {
    return actualState->position + (actualState->vel * ctrlPeriod + outputAcc(desiredState, actualState) * ctrlPeriod * ctrlPeriod / 2.0);
  }


};



#endif //IMP_CONTROLLER_H
