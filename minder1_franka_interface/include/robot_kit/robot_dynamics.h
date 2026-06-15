#ifndef ROBOT_DYNAMICS_H
#define ROBOT_DYNAMICS_H
//pinocchio
#include "pinocchio/parsers/urdf.hpp"
#include "pinocchio/algorithm/frames.hpp"
// RBDyn
#include <urdf/model.h>
//Track_ik
// #include <trac_ik/trac_ik.hpp>
//IkFast
#define IKFAST_HAS_LIBRARY

#include <stdio.h>
#include <stdlib.h>

#include <chrono>
#include <Eigen/Core>
#include <robot_kit/robot_jacobian.h>
#include <robot_kit/pose.h>
//#include <robot_state.h>


//using namespace pinocchio;

class Pinocchio_Model{
public:
  pinocchio::Model model;
  pinocchio::Data data;
  Pinocchio_Model(std::string urdfDir)
  {
    pinocchio::urdf::buildModel(urdfDir,model);
    pinocchio::Data _data(model);
    data = _data;
  }
};


template<size_t N>
struct Joint_Dynamics{
public:
  Eigen::Matrix<double,N,N> M, C;
  Eigen::Matrix<double,N,1> G, Tc, Te;

  const size_t nJoints;

  Joint_Dynamics():nJoints(N){
  }

};

template<size_t M=6>
class Cartesian_Dynamics{
public:
  Eigen::Matrix<double,M,M> lambda; // mju = B + H
  Eigen::Matrix<double,M, Eigen::Dynamic> mju, B, H; // mju = B + H
  Eigen::Matrix<double,M,1> p;

  template<size_t N>
  inline void lambdaProjection(const Eigen::Matrix<double, N, N>& Mq, Jacobian<N, M>& J){
    lambda = (J.J() * Mq.inverse() * J.J().transpose()).inverse();
  }

  template<size_t N>
  inline void mjuProjection(const Eigen::Matrix<double, N, N>& Mq, const Eigen::Matrix<double, N, N>& C, Jacobian<N, M>& J, const Eigen::Matrix<double, N, M>& dJ_dt){
    lambdaProjection<N>(Mq,J);
    mjuProjection(C, J, dJ_dt);
  }

  template<size_t N>
  inline void mjuProjection(const Eigen::Matrix<double, N, N>& C, Jacobian<N, M>& J, const Eigen::Matrix<double, N, M>& dJ_dt){
    mju.resize(M,N);
    BProjection(C,J);
    computeH(J,dJ_dt);
    mju = B + H;
  }

  template<size_t N>
  inline void BProjection(const Eigen::Matrix<double, N, N>& C, Jacobian<N, M>& J){
    B.resize(M,N);
    B = J.inverse().transpose() * C;
  }

  template<size_t N>
  inline void computeH(const Eigen::Matrix<double, N, N>& Mq, Jacobian<N, M>& J){
    lambdaProjection<N>(Mq,J);
    computeH(J);
  }

  template<size_t N>
  inline void computeH(Jacobian<N, M>& J){
    H.resize(M,N);
    H = -lambda * J.dJ();
  }

  template<size_t N>
  inline void pProjection(const Eigen::Matrix<double, N, 1>& G, Jacobian<N, M>& J){
    p = J.inverse().transpose() * G;
  }

  template<size_t N>
  inline Eigen::Matrix<double, M, 1> forceProjection(const Eigen::Matrix<double, N, 1>& tau, Jacobian<N, M>& J){
    return J.inverse().transpose() * tau;
  }

  template<size_t N>
  void allProjection(Joint_Dynamics<N>& joint, Jacobian<N, M>& J, const Jacobian<N, M>& dJ_dt){
    mju.resize(M,N);
    B.resize(M,N);
    H.resize(M,N);
    auto JIT = J.inverse().transpose();
    lambda = (J.J().transpose() * joint.M.inverse() * J.J()).inverse();
    B = JIT * joint.C;
    H = -lambda * dJ_dt;
    mju = B + H;
    p = JIT * joint.G;
  }

};


//class Tool_Dynamics{
//public:
//  Eigen::Matrix<double,6,6> lambda, mju, B, H; // mju = B + H

//  // same frame
//  Eigen::Matrix<double,3,1> gravityAcc;
//  Eigen::Matrix<double,3,1> gravity;
//  double mass;
//  Eigen::Matrix<double,3,1> barycenter;
//  Eigen::Matrix<double,3,3> inertia;

//  void set(const Tool_Args& tool){
//    mass = tool.mass;
//    barycenter = tool.barycenter;
//    inertia = tool.inertia;
//  }

//  Eigen::Matrix<double,6,1> ForwardDynamics(const State_Cartesian& state){
//    Eigen::Matrix<double,3,1> a = state.acc.head(3);
//    Eigen::Matrix<double,3,1> w = state.vel.head(3);
//    Eigen::Matrix<double,3,1> biasTau = mass * barycenter;
//    Eigen::Matrix<double,6,1> force;
//    force.head(3) = mass * (a + gravityAcc) + a.cross(biasTau) + w.cross(w.cross(biasTau));
//    force.tail(3) = biasTau.cross(a + gravityAcc) + inertia * a + w.cross(inertia * w);
//    return force;
//  }
//};


class Arm_Angle_Config{
public:
  Pose pose_j2_j6;
  Pose pose_j2_j4;
  double l24, l46, l26;
  double Pitch, yaw, angle_426;
  Eigen::Vector3d p_j2_j6, p_j2_j4, p_j2_j4_Null0;

  Arm_Angle_Config(double _l24 = 0.42,double _l46 = 0.4){
    l24 = _l24;
    l46 = _l46;
  }

  inline void computeTriangleConfig(Pose& pose_w_j2, Pose& pose_w_j6){
    pose_j2_j6 = Eigen::Matrix<double,4,4>(pose_w_j2.inverse_T() * pose_w_j6.T());
    p_j2_j6 = pose_j2_j6.translation();
    l26 = p_j2_j6.norm();
    Pitch = std::atan2(p_j2_j6[1], p_j2_j6[0]);
    yaw = std::atan2(p_j2_j6[2], p_j2_j6.head(2).norm());
    angle_426 = std::acos((l24*l24 + l26*l26 - l46*l46)/(2*l24*l26));
    p_j2_j4_Null0[0] = l24 * cos(yaw + angle_426) * std::cos(Pitch);
    p_j2_j4_Null0[1] = l24 * cos(yaw + angle_426) * std::sin(Pitch);
    p_j2_j4_Null0[2] = l24 * sin(yaw + angle_426);
    //    std::cout <<"pose_w_j2 \n" << pose_w_j2 << std::endl;
    //    std::cout <<"pose_w_j6 \n" << pose_w_j6 << std::endl;
    //    std::cout <<"p_j2_j6 \n" << p_j2_j6.transpose() << std::endl;
    //    std::cout <<"Pitch \n" << Pitch << std::endl;
    //    std::cout <<"yaw \n" << yaw << std::endl;
    //    std::cout <<"angle_426 \n" << angle_426 << std::endl;
//    std::cout <<"p0_j2_j4 \n" << p0_j2_j4.transpose() << std::endl;
  }

  double getJ2(Pose pose_w_j2, Pose pose_w_j6, double Arm_Angle){
    computeTriangleConfig(pose_w_j2, pose_w_j6);
    Eigen::AngleAxisd rotAA(Arm_Angle, p_j2_j6.normalized());
    rotAA.Identity();
    Eigen::Vector3d p_j2_j4_target = pose_w_j2.rotation() * rotAA.matrix() * p_j2_j4_Null0;

//    std::cout << "*****************************************************" << std::endl;
//    std::cout << "rotAA.axis()  " << rotAA.axis() << std::endl;
//    std::cout << "rotAA.angle()  " << rotAA.angle() << std::endl;
//    std::cout << "rotAA.matrix()  " << rotAA.matrix() << std::endl;
//    std::cout << "p_j2_j4_target  " << p_j2_j4_target << std::endl;
//    std::cout << "J2  " << std::atan2(p_j2_j4_target.head(2).norm(),p_j2_j4_target[2]) << std::endl;

//    Eigen::AngleAxisd rotAA2(-Arm_Angle, p_j2_j6.normalized());
//    rotAA2.Identity();
//    Eigen::Vector3d p_j2_j4_target2 = pose_w_j2.rotation() * rotAA2.matrix() * p_j2_j4_Null0;

//    std::cout << "*****************************************************" << std::endl;
//    std::cout << "rotAA.axis()  " << rotAA2.axis() << std::endl;
//    std::cout << "rotAA.angle()  " << rotAA2.angle() << std::endl;
//    std::cout << "rotAA.matrix()  " << rotAA2.matrix() << std::endl;
//    std::cout << "p_j2_j4_target  " << p_j2_j4_target2 << std::endl;
//    std::cout << "J22  " << std::atan2(p_j2_j4_target2.head(2).norm(),p_j2_j4_target[2]) << std::endl;

    return std::atan2(p_j2_j4_target.head(2).norm(),p_j2_j4_target[2]);
  }

  double getNullAngle(Pose pose_w_j2, Pose pose_w_j4, Pose pose_w_j6){
    computeTriangleConfig(pose_w_j2, pose_w_j6);
    pose_j2_j4 = Eigen::Matrix<double,4,4>(pose_w_j2.inverse_T() * pose_w_j4.T());
    p_j2_j4 = pose_j2_j4.translation();
    Eigen::Vector3d pedal_42_26 = std::cos(angle_426) * l24 / l26 * p_j2_j6;
    double l_4_pedal = std::sin(angle_426) * l24;
    double l_4_4Null0 = std::sqrt((p_j2_j4_Null0 - p_j2_j4).squaredNorm());
    double nullAngle = std::acos((l_4_pedal*l_4_pedal * 2.0 - l_4_4Null0*l_4_4Null0)/(2.0*l_4_pedal*l_4_pedal));
    Eigen::AngleAxisd rotAA1(nullAngle, p_j2_j6.normalized());
    rotAA1.Identity();
    Eigen::Vector3d p_j2_j4_target1 = pose_w_j2.rotation() * rotAA1.matrix() * p_j2_j4_Null0;

    Eigen::AngleAxisd rotAA2(-nullAngle, p_j2_j6.normalized());
    rotAA2.Identity();
    Eigen::Vector3d p_j2_j4_target2 = pose_w_j2.rotation() * rotAA2.matrix() * p_j2_j4_Null0;

    Eigen::AngleAxisd rotAA3(-45*M_PI/180.0, p_j2_j6.normalized());
    rotAA3.Identity();
    Eigen::Vector3d p_j2_j4_target3 = pose_w_j2.rotation() * rotAA3.matrix() * p_j2_j4_Null0;

    double error1 = (p_j2_j4_target1 - p_j2_j4).squaredNorm();
    double error2 = (p_j2_j4_target2 - p_j2_j4).squaredNorm();

    nullAngle = error1 < error2 ? nullAngle : -nullAngle;

//    std::cout << "*****************************************************" << std::endl;
//    std::cout << "pose_w_j2  " << pose_w_j2 << std::endl;
//    std::cout << "pose_w_j4  " << pose_w_j4 << std::endl;
//    std::cout << "pose_w_j6  " << pose_w_j6 << std::endl;
//    std::cout << "pose_j2_j4  " << pose_j2_j4 << std::endl;
//    std::cout << "p_j2_j4_target1  " << p_j2_j4_target1 << std::endl;
//    std::cout << "p_j2_j4_target2  " << p_j2_j4_target2 << std::endl;
//    std::cout << "p_j2_j4_target3  " << p_j2_j4_target3 << std::endl;

//    std::cout << "rotAA1.axis()  " << rotAA1.axis() << std::endl;
//    std::cout << "rotAA1.angle()  " << rotAA1.angle() << std::endl;
//    std::cout << "rotAA1.matrix()  " << rotAA1.matrix() << std::endl;

//    std::cout << "rotAA2.axis()  " << rotAA2.axis() << std::endl;
//    std::cout << "rotAA2.angle()  " << rotAA2.angle() << std::endl;
//    std::cout << "rotAA2.matrix()  " << rotAA2.matrix() << std::endl;

//    std::cout << "rotAA3.axis()  " << rotAA3.axis() << std::endl;
//    std::cout << "rotAA3.angle()  " << rotAA3.angle() << std::endl;
//    std::cout << "rotAA3.matrix()  " << rotAA3.matrix() << std::endl;

//    std::cout << "error1 " << error1 << std::endl;
//    std::cout << "error2  " << error2 << std::endl;

//    std::cout << "pose_j2_j6  " << pose_j2_j6 << std::endl;
//    std::cout << "p_j2_j4_Null0  " << p_j2_j4_Null0.transpose() << std::endl;
//    std::cout << "pedal_42_26  " << pedal_42_26.transpose() << std::endl;
//    std::cout << "l_4_pedal  " << l_4_pedal << std::endl;
//    std::cout << "l_4_4Null0  " << l_4_4Null0 << std::endl;
//    std::cout << "nullAngle  " << nullAngle << std::endl;
    return nullAngle;
  }

};


template<size_t N, size_t M=6>
class Redundant_Dynamics{
private:
public:
  Eigen::Matrix<double,N,N> lambda, mju, B, H;
  Eigen::Matrix<double,N,1> p;

  Eigen::Matrix<double,M,M>& lambdaM(){
    return lambda.topLeftCorner(M, M);
  }

  Eigen::Matrix<double,N-M,N-M>& lambdaR(){
    return lambda.bottomRightCorner(N-M, N-M);
  }

  Eigen::Matrix<double,M,M>& mjuM(){
    return mju.topRows(M);
  }

  Eigen::Matrix<double,N-M,N-M>& mjuR(){
    return mju.bottomRows(N-M);
  }

  Eigen::Matrix<double,M,M>& BM(){
    return B.topRows(M);
  }

  Eigen::Matrix<double,N-M,N-M>& BR(){
    return B.bottomRows(N-M);
  }

  Eigen::Matrix<double,M,M>& HM(){
    return H.topRows(M);
  }

  Eigen::Matrix<double,N-M,N-M>& HR(){
    return H.bottomRows(N-M);
  }


  Eigen::Matrix<double,M,1>& pM(){
    return p.topRows(M);
  }

  Eigen::Matrix<double,N-M,1>& pR(){
    return p.bottomRows(N-M);
  }


  inline void lambdaProjection(const Eigen::Matrix<double, N, N>& Mq, Jacobian<N, 6>& J){
    lambdaM() = (J.J().transpose() * Mq.inverse() * J.J()).inverse();
    lambdaR() = J.Z() * Mq * J.Z().transpose();
  }

  inline void mjuProjection(const Eigen::Matrix<double, N, N>& Mq, const Eigen::Matrix<double, N, N>& C, Jacobian<N, M>& J, const Eigen::Matrix<double, N, M>& dJ_dt){
    lambdaM() = (J.J().transpose() * Mq.inverse() * J.J()).inverse();
    lambdaR() = J.Z() * Mq * J.Z().transpose();
    mjuProjection(C, J, dJ_dt);
  }

  inline void mjuProjection(const Eigen::Matrix<double, N, N>& C, Jacobian<N, M>& J, const Eigen::Matrix<double, N, M>& dJ_dt){
    BProjection(C, J);
    computeH(J, dJ_dt);
    mjuM() = BM() + HM();
    mjuR() = BR() + HR();
  }

  inline void BProjection(const Eigen::Matrix<double, N, N>& C, Jacobian<N, M>& J){
    BM() = J.WInverse().transpose() * C;
    BM() = J.JN() * C;
  }

  inline void computeH(const Eigen::Matrix<double, N, N>& Mq, Jacobian<N, M>& J){
    lambdaProjection(Mq, J);
    computeH(J);
  }

  inline void computeH(Jacobian<N, M>& J){
    HM() = -lambdaM() * J.dJ();
    HR() = lambdaR() * J.JN() * J.dZ().transpose() * J.JN();
  }

  inline void pProjection(const Eigen::Matrix<double, N, 1>& G, Jacobian<N, M>& J){
    pM() = J.WInverse().transpose() * G;
    pR() = J.JN() * G;
  }

  inline Eigen::Matrix<double, M, 1> forceCartesian(const Eigen::Matrix<double, N, 1>& tau, Jacobian<N, M>& J){
    Eigen::Matrix<double,N,1> ret;
    ret.head(M) = J.WInverse().transpose() * tau;
    ret.tail(N-M) = J.JN() * tau;
    return ret;
  }

  inline Eigen::Matrix<double, N-M, 1> forceNull(const Eigen::Matrix<double, N, 1>& tau, Jacobian<N, M>& J){
    Eigen::Matrix<double,N,1> ret;
    ret.head(M) = J.WInverse().transpose() * tau;
    ret.tail(N-M) = J.JN() * tau;
    return ret;
  }

  inline Eigen::Matrix<double, N, 1> forceProjection(const Eigen::Matrix<double, N, 1>& tau, Jacobian<N, M>& J){
    Eigen::Matrix<double,N,1> ret;
    ret.head(M) = J.WInverse().transpose() * tau;
    ret.tail(N-M) = J.JN() * tau;
    return ret;
  }

  void allProjection(Joint_Dynamics<N>& joint, Jacobian<N, M>& J){
    lambdaM() = (J.J().transpose() * joint.M.inverse() * J.J()).inverse();
    lambdaR() = J.Z() * joint.M * J.Z().transpose();
    BM() = J.WInverse().transpose() * joint.C;
    BM() = J.JN() * joint.C;
    HM() = -lambdaM() * J.dJ();
    HR() = lambdaR() * J.JN() * J.dZ().transpose() * J.JN();
    pM() = J.WInverse().transpose() * joint.G;
    pR() = J.JN() * joint.G;
  }
};


template <class MatT>
Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> pseudo_inverse(const MatT& mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-4}) // choose appropriately
{
  typedef typename MatT::Scalar Scalar;
  auto svd = mat.jacobiSvd(Eigen::ComputeFullU | Eigen::ComputeFullV);
  const auto& singularValues = svd.singularValues();
  Eigen::Matrix<Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> singularValuesInv(mat.cols(), mat.rows());
  singularValuesInv.setZero();
  for (unsigned int i = 0; i < singularValues.size(); ++i) {
    if (singularValues(i) > tolerance) {
      singularValuesInv(i, i) = Scalar{1} / singularValues(i);
    }
    else {
      singularValuesInv(i, i) = Scalar{0};
    }
  }
  return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
}



#endif // ROBOT_DYNAMICS_H
