#ifndef ROBOT_JACOBIAN_H
#define ROBOT_JACOBIAN_H

#include <stdio.h>
#include <stdlib.h>

#include <chrono>
#include <Eigen/Core>

#include <robot_kit/pose.h>

enum Z_Type{
  ordinary,
  multiDet,
  getBySVD
};

template<size_t N, size_t M = 6>
class Jacobian{
private:
  Eigen::Matrix<double, M, N> J_;
  Eigen::Matrix<double, N, M> JI_;
  Eigen::Matrix<double, N, N> W_;
  Eigen::Matrix<double, N, M> JWI_;
  Eigen::Matrix<double, N-M, N> Z_;
  Eigen::Matrix<double, N-M, N> JN_;
  Eigen::Matrix<double, N, N> NP_;
  Eigen::Matrix<double, M, N> dJ_;
  Eigen::Matrix<double, M, N> dZ_;
  Eigen::Matrix<int, N, 1> JaCols; //1 = ja or 0 = jb;
  size_t JMark ,JIMark, JWIMark, ZMark, JNMark, NPMark, dJMark, dZMark;
  Z_Type ZType;

  Eigen::Matrix<double, M, N> dJ_dq_[N];
  inline void updateJM(){
    ++JMark;
//    std::cout << "updateJM*************************************" << std::endl;
  }

  inline void updateJIM(){
    JIMark = JMark;
  }

  inline void updateJWIM(){
    JWIMark = JMark;
  }

  inline void updateZM(const Z_Type& type){
    ZMark = JMark;
    ZType = type;
  }

  inline void updateJNM(){
    JNMark = JMark;
  }

  inline void updateNPM(){
    NPMark = JMark;
  }

  inline void updatedJM(){
    dJMark = JMark;
  }

  inline void updatedZM(){
    dZMark = JMark;
  }

public:

  Jacobian(){
    JMark = JIMark = JWIMark = ZMark = JNMark = NPMark = dJMark = 0;
    W_.setIdentity();
  }

  void activeUpdateJMark(){
    ++JMark;
  }

  inline void setW(const Eigen::Matrix<double, N, N>& _W){
    if(_W.cols() != N || _W.rows() != N){
      std::runtime_error("Jacobian::setW: input _W.cols() != N || _W.rows() != N\n");
    }
    W_ = _W;
  }

  inline void setJ(Eigen::Matrix<double, M, N> _J){
    J_ = _J;
    updateJM();
  }

  inline void setdJ(Eigen::Matrix<double, M, N> _dJ){
    dJ_ = _dJ;
    updatedJM();
  }

  inline void setJ(Eigen::Matrix<double, M, N> _J, Eigen::Matrix<double, M, N> _dJ){
    J_ = _J;
    updateJM();
    setdJ(_dJ);
  }

  inline void setdJ_dqi(Eigen::Matrix<double, M, N> _dJ_dqi,int i){
    dJ_dq_[i] = _dJ_dqi;
    updateJM();
  }

  inline const Eigen::Matrix<double, M, N>& dJ_dqi(int i) const{
    return dJ_dq_[i];
  }

  inline Eigen::Matrix<double, M, N>& dJ_dqi(int i){
    return dJ_dq_[i];
  }

  inline const Eigen::Matrix<double, M, N>& J() const{
    return J_;
  }

  inline Eigen::Matrix<double, M, N>& J() {
    return J_;
  }

  inline void operator = (Eigen::Matrix<double, M, N> _J){
    J_ = _J;
    updateJM();
  }

  inline bool operator == (Jacobian<N> _J){
    if(_J.J() == J_){
      return true;
    }else {
      return false;
    }
  }

  inline Eigen::Matrix<double, N, M> inverse(double tolerance = 1e-4){
    if(JIMark != JMark){
      JI_ = MPI(J_, tolerance);
      updateJIM();
    }
    return JI_;
  }

  inline Eigen::Matrix<double, N, M> WInverse(double tolerance = 1e-4){
    if(JWIMark != JMark){
      Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> WI = MPI(W_);
      JWI_ = WI * J_.transpose() * MPI(J_ * WI * J_.transpose());
      updateJWIM();
    }
    return JWI_;
  }

  inline Eigen::Matrix<double, N, M> WInverse(const Eigen::Matrix<double, N, N>& _W, double tolerance = 1e-4){
    if(_W != W_ || JWIMark != JMark){
      setW(_W);
      auto WI = MPI(W_);
      JWI_ = WI * J_.transpose() * MPI(J_ * WI * J_.transpose());
      updateJWIM();
    }
    return JWI_;
  }

  inline Eigen::Matrix<double,N-M,N> Z(Z_Type type_ = ordinary){
    if(ZMark == JMark && ZType == type_){
      return Z_;
    }
    Eigen::Matrix<double, M, M> Ja;
    Eigen::Matrix<double, M, N-M> Jb;
    if(type_ == ordinary || type_ == multiDet){
      JaCols.head(M).setOnes();
      JaCols.tails(N-M).setZero();
      int i = 0, j = 0, k = 0;
      for(; i<N; ++i){
        if(JaCols == 1 && j < M){
          Ja.col(j) = J_.col(i);
          ++j;
        }else if(k < N-M){
          Jb.col(j) = J_.col(i);
          ++k;
        }else{
          Ja.col(j) = J_.col(i);
          ++j;
        }
      }
    }

    switch(type_){
    case ordinary:
    {
      Z_.topLeftCorner(M,M) = -(MPI(Ja) * Jb).transpose();
      Z_.bottomRightCorner(N-M, N-M).setIdentity();
    }
      break;
    case multiDet:
    {
      Z_.topLeftCorner(M,M) = -(MPI(Ja) * Jb).transpose();
      Z_.bottomRightCorner(N-M, N-M).setIdentity();
      Z_ = Z_ * Ja.determinant();
    }
      break;
    case getBySVD:

      break;
    }
    updateZM(type_);
    return Z_;
  }

  inline Eigen::Matrix<double,N-M,N> JN(const Eigen::Matrix<double,N,N-M>& _W, Z_Type type_ = ordinary){
    if(JNMark == JMark && ZType == type_ && _W == W_){
      return JN;
    }
    setW(_W);
    Z(type_);
    Eigen::Matrix<double,N,N> temp = Z_ * W_ * Z_.transpose();
    JN_ = MPI(temp) * Z_ * W_;
    updateJNM();
    return JN_;
  }

  inline Eigen::Matrix<double,N-M,N> JN(Z_Type type_ = ordinary){
    if(JNMark == JMark && ZType == type_){
      return JN;
    }
    Z(type_);
    Eigen::Matrix<double,N,N> temp = Z_ * W_ * Z_.transpose();
    JN_ = MPI(temp) * Z_ * W_;
    updateJNM();
    return JN_;
  }

  inline Eigen::Matrix<double,N,N> NP(const Eigen::Matrix<double,N,N-M>& _W, double tolerance = 1e-4){
    if(NPMark == JMark && _W == W_){
      return NP_;
    }
    setW(_W);
    NP_.setIdentity();
    NP_ = NP_ - J_.transpose() * WInverse(tolerance).transpose();
    updateNPM();
    return NP_;
  }

  inline Eigen::Matrix<double,N,N> NP(double tolerance = 1e-4){
    if(NPMark == JMark){
      return NP_;
    }
    NP_.setIdentity();
    NP_ = NP_ - J_.transpose() * WInverse(tolerance).transpose();
    updateNPM();
    return NP_;
  }

  inline Eigen::Matrix<double,M,N>& dJ(){
    return dJ_;
  }

  inline const Eigen::Matrix<double,M,N>& dJ() const{
    return dJ_;
  }

  inline Eigen::Matrix<double,N-M,N> dZ(Z_Type type_ = ordinary){
    if(dJMark != JMark){
      std::runtime_error("Jacobian::dZ(): not update dJ");
    }
    if(dZMark == JMark){
      return dZ_;
    }
    Z(type_);
    Eigen::Matrix<double, M, M> Ja, dJa;
    Eigen::Matrix<double, M, N-M> Jb, dJb;
    if(type_ == ordinary || type_ == multiDet){
      JaCols.head(M).setOnes();
      JaCols.tails(N-M).setZero();
      int i = 0, j = 0, k = 0;
      for(; i<N; ++i){
        if(JaCols == 1 && j < M){
          Ja.col(j) = J_.col(i);
          dJa.col(j) = dJ_.col(i);
          ++j;
        }else if(k < N-M){
          Jb.col(j) = J_.col(i);
          dJb.col(j) = dJ_.col(i);
          ++k;
        }else{
          Ja.col(j) = J_.col(i);
          dJa.col(j) = dJ_.col(i);
          ++j;
        }
      }
    }

    switch(type_){
    case ordinary:
    {
      Eigen::Matrix<double, M, M>  JaInverse = MPI(Ja);
      dZ_.topLeftCorner(M,M) = -((JaInverse * dJb) + (-(JaInverse * dJa * JaInverse) * Jb)).transpose();
      Z_.bottomRightCorner(N-M, N-M).setZero();
    }
      break;
    case multiDet:
    {
      Eigen::Matrix<double, M, M>  JaInverse = MPI(Ja);
      double JaDet = Ja.determinant();
      double dJaDet = JaDet * (JaInverse * dJa).trace();

      dZ_.topLeftCorner(M,M) = - (JaDet * ((JaInverse * dJb)
                                           + (-(JaInverse * dJa * JaInverse) * Jb))
                                  + dJaDet * (JaInverse * Jb)).transpose();
      Z_.bottomRightCorner(N-M, N-M) = Eigen::MatrixXd::Identity(N-M, N-M) * dJaDet;
    }
      break;
    case getBySVD:

      break;
    }
    updateNPM();
  }

  inline Eigen::Matrix<double,N-M,N> dZ(Eigen::Matrix<double, M, N> _dJ){
    if(_dJ == dJ_){
      return dZ_;
    }
    setdJ(_dJ);
    return dZ();
  }

  template <class MatT>
  inline Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> MPI(const MatT& mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-5}) // choose appropriately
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
        //        std::cout << "singularValues" << singularValues(i) << std::endl;
      }
    }
    return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
  }

};






#endif // ROBOT_JACOBIAN_H
