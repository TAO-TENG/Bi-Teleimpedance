#ifndef SCREW_IMP_LIMIT_H
#define SCREW_IMP_LIMIT_H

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
#include <Eigen/Eigenvalues>
//#include "iiwa_driver/common_tools.h"
#include "robot_kit/robot_state.h"
#include "imp/screw.h"
#include "imp/screw_imp_controller.h"
#include "robot_kit/robot_jacobian.h"
#include "robot_kit/robot_state.h"
#include "imp/qp_slover.h"


class Screw_Imp_Limit{
public:
  // eigenvalue and vector
  Eigen::GeneralizedEigenSolver<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> gesDD;
  Eigen::EigenSolver<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> esDD;

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type maxLimit(Parameters_Limit PL_type, M_type & M, M_type& M_max, std::vector<M_type>& B={{0}}){
    M_type ret = M;
    switch (PL_type){
    case eigenvalue_direction:
      ret = maxLimitEigenvalue(M, M_max);
      break;
    case conservative_direction:
      ret = maxLimitConservative(M, M_max);
      break;
    case specificed_eigenvalue_direction:
      ret = maxLimitSpecificed(M, M_max, B);
      ret =  maxLimitEigenvalue(ret, M_max);
      break;
    case specificed_conservative_direction:
      ret = maxLimitSpecificed(M, M_max, B);
      ret =  maxLimitConservative(ret, M_max);
      break;
    default:
      break;
    }
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type minLimit(Parameters_Limit PL_type, M_type& M, M_type& M_min, std::vector<M_type>& B={{0}}){
    M_type ret = M;
    switch (PL_type){
    case eigenvalue_direction:
      ret = minLimitEigenvalue(M, M_min);
      break;
    case conservative_direction:
      ret = minLimitConservative(M, M_min);
      break;
    case specificed_eigenvalue_direction:
      ret = minLimitSpecificed(M, M_min, B);
      ret =  minLimitEigenvalue(ret, M_min);
      break;
    case specificed_conservative_direction:
      ret = minLimitSpecificed(M, M_min, B);
      ret =  minLimitConservative(ret, M_min);
      break;
    default:
      break;
    }
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type maxLimitEigenvalue(M_type & M, M_type& M_max){
    M_type ret = M;
    esDD.compute(M_max - M);
    Eigen::Matrix<double, Eigen::Dynamic, 1> lamada = esDD.eigenvalues().real();
    for(int i =0; i<lamada.rows(); ++i){
      if(lamada[i] < 0.0){
        ret += esDD.eigenvectors().real().col(i) * lamada[i] * esDD.eigenvectors().real().col(i).transpose();
      }
    }
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type minLimitEigenvalue(M_type& M, M_type& M_min){  // M : matrix
    M_type ret = M;
    esDD.compute(M - M_min);
    Eigen::Matrix<double, Eigen::Dynamic, 1> lamada = esDD.eigenvalues().real();
    //    std::cout << "***************  " << lamada.transpose() <<std::endl;
    for(int i =0; i<lamada.rows(); ++i){
      if(lamada[i] < 0.0){
        ret -= esDD.eigenvectors().real().col(i) * lamada[i] * esDD.eigenvectors().real().col(i).transpose();
      }
    }
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type maxLimitConservative(M_type& M, M_type& M_max){
    M_type ret = M;
    M_type epsilon_M;
    double epsilon = 1e-2;
    epsilon_M.resize(M.rows(),M.cols());
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M * epsilon;
    M_type temp_M = M_max - M - epsilon_M;
//    std::cout << "M " << M << std::endl;
//    std::cout << "M_max " << M_max << std::endl;
    double lamdaci = minGEV(temp_M, M);
//    std::cout << "@@@@@@@@@@@@lamdaci " << lamdaci << std::endl;

    if(lamdaci > 0){
      lamdaci = 0;
    }else if(lamdaci < -1.0){
      lamdaci = -1.0;
    }
    ret = M + lamdaci * M;
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type maxLimitSpecificed(M_type& M, M_type& M_max, std::vector<M_type>& B){ // B: base matrix
    double epsilon = 1e-2;
    bool limit_success = false;
    M_type rest_M;
    M_type ret = M;
    M_type epsilon_M;

    epsilon_M.resize(M.rows(),M.cols());
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;
    rest_M = M_max - M - epsilon_M;

    if(rest_M.eigenvalues().real().minCoeff() >= 0){
      limit_success = true;
    }

    double lamdaci;
    if(!limit_success){
      for (int i = 0; i<B.size(); ++i) {
        if(B[i].rows() != B[i].cols()){
          continue;
        }

        lamdaci = minGEV(rest_M, B[i]);
        if(lamdaci > 0){
          lamdaci = 0;
        }

        ret = ret + lamdaci * B[i];
        rest_M = M_max - ret - epsilon_M;
        if(rest_M.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
      }
    }
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type minLimitConservative(M_type& M, M_type& M_min){
    M_type ret = M;
    M_type epsilon_M;
    double epsilon = 1e-2;
    epsilon_M.resize(M.rows(),M.cols());
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;
    M_type temp_M = M_min - M - epsilon_M;
    double lamdaci = maxGEV(temp_M, M);
    if(lamdaci < 0){
      lamdaci = 0;
    }
//    std::cout << "#################  " << lamdaci <<std::endl;
    ret = M + lamdaci * M;
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  M_type minLimitSpecificed(M_type& M, M_type& M_min, std::vector<M_type>& B){ // B: base matrix
    double epsilon = 1e-2;
    bool limit_success = false;
    M_type rest_M;
    M_type ret = M;
    M_type epsilon_M;

    epsilon_M.resize(M.rows(),M.cols());
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;
    rest_M = M_min - M - epsilon_M;

    if(rest_M.eigenvalues().real().minCoeff() >= 0){
      limit_success = true;
    }

    double lamdaci, lamdaci_min;
    if(!limit_success){
      for (int i = 0; i<B.size(); ++i) {
        if(B[i].rows() != B[i].cols()){
          continue;
        }
        lamdaci = minGEV(rest_M, B[i]);
        lamdaci_min = -minGEV(M, B[i]);
        if(lamdaci > 0){
          lamdaci = 0;
        }else if(lamdaci < lamdaci_min){
          lamdaci = lamdaci_min;
        }
        ret = ret + lamdaci * B[i];
        rest_M = M_min - ret - epsilon_M;
        if(rest_M.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
      }
    }
    return ret;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  double minGEV(M_type A, M_type B){
    if(A.determinant() == 0){
      A = A + Eigen::MatrixXd::Identity(A.rows(),A.cols()) * 1e-5;
    }
    double x = std::numeric_limits<double>::max();

    gesDD.compute(A,B,false);
    Eigen::Matrix<double,Eigen::Dynamic,1> X = gesDD.eigenvalues().real();
//    std::cout << "X  " << X.transpose() <<std::endl;s
    for (int i=0; i<X.size(); ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::min(X[i], x);
      }
    }
    return x;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  double maxGEV(M_type A, M_type B){
    if(A.determinant() == 0){
      A = A + Eigen::MatrixXd::Identity(A.rows(),A.cols()) * 1e-5;
    }
    double x = std::numeric_limits<double>::min();
    gesDD.compute(A,B,false);
    Eigen::Matrix<double,Eigen::Dynamic,1> X = gesDD.eigenvalues().real();
    for (int i=0; i<X.size(); ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::max(X[i], x);
      }
    }
    return x;
  }

};


template<size_t N, size_t M>  // N = joint num //M = max QP limit num
class Hierarchical_Screw3_Imp_Limit{
public:

  Eigen::Matrix<double,N,N> KK_max;
  Eigen::Matrix<double,N,N> KK_min;
  Eigen::Matrix<double,N,N> KD_max;
  Eigen::Matrix<double,N,N> KD_min;
  Eigen::Matrix<double,N,N> KF_max;
  Eigen::Matrix<double,N,N> KF_min;

  Eigen::Matrix<double,6,6> Cc_max;
  Eigen::Matrix<double,6,6> Cc_min;
  Eigen::Matrix<double,6,6> Ac_max;
  Eigen::Matrix<double,6,6> Ac_min;
  Eigen::Matrix<double,6,6> Uc_max;
  Eigen::Matrix<double,6,6> Uc_min;

  Eigen::Matrix<double,6,6> Hc_min;
  Eigen::Matrix<double,6,6> Hc_max;

  //  std::vector<Eigen::Matrix<double,6,6>> Cci_max;
  std::vector<Eigen::Matrix<double,6,6>> Cci_min;
  //  std::vector<Eigen::Matrix<double,6,6>> Aci_max;
  std::vector<Eigen::Matrix<double,6,6>> Aci_min;
  //  std::vector<Eigen::Matrix<double,6,6>> Uci_max;
  std::vector<Eigen::Matrix<double,6,6>> Uci_min;

  std::vector<Eigen::Matrix<double,6,6>> Cci;
  std::vector<Eigen::Matrix<double,6,6>> Aci;
  std::vector<Eigen::Matrix<double,6,6>> Uci;

  Eigen::Matrix<double,N,N> KG;
  Eigen::Matrix<double,N,N> KA;
  //  Eigen::Matrix<double,N,N> KU;
  Eigen::Matrix<double,N,N> KI_max;
  Eigen::Matrix<double,N,N> KI_min;

  Eigen::Matrix<double,N,N> Mq;
  Eigen::Matrix<double,6,6> Mc;

  bool softHLimit = false;
  bool softDLimit = false;
  bool softKLimit = false;

  bool KLmaxed = false;
  bool DLmaxed = false;
  bool HLmaxed = false;
  bool KLmined = false;
  bool DLmined = false;
  bool HLmined = false;

  bool FLimited = false;

  SQProblem qp;

  Screw_Imp_Limit SIL;

  Eigen::GeneralizedEigenSolver<Eigen::Matrix<double,N,N>> ges;
  Eigen::GeneralizedEigenSolver<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> gesDD;
  Eigen::EigenSolver<Eigen::Matrix<double, 6, 6>> es66;
  Eigen::EigenSolver<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> esDD;


  Hierarchical_Screw3_Imp_Limit():ges(N),qp(6,M){

  }

  void setKFLimit(Eigen::Matrix<double,N,N> KF_min_, Eigen::Matrix<double,N,N> KF_max_){
    KF_min = KF_min_;
    KF_max = KF_max_;
  }

  void setKDLimit(Eigen::Matrix<double,N,N> KD_min_, Eigen::Matrix<double,N,N> KD_max_){
    KD_min = KD_min_;
    KD_max = KD_max_;
  }

  void setKKLimit(Eigen::Matrix<double,N,N> KK_min_, Eigen::Matrix<double,N,N> KK_max_){
    KK_min = KK_min_;
    KK_max = KK_max_;
  }

  void setKFLimit(Eigen::Matrix<double,N,1> KF_min_, Eigen::Matrix<double,N,1> KF_max_){
    KF_min.fill(0);
    KF_max.fill(0);
    for (int i = 0; i < N; ++i) {
      KF_min(i,i) = KF_min_[i];
      KF_max(i,i) = KF_max_[i];
    }
  }

  void setKDLimit(Eigen::Matrix<double,N,1> KD_min_, Eigen::Matrix<double,N,1> KD_max_){
    KD_min.fill(0);
    KD_max.fill(0);
    for (int i = 0; i < N; ++i) {
      KD_min(i,i) = KD_min_[i];
      KD_max(i,i) = KD_max_[i];
    }
  }

  void setKKLimit(Eigen::Matrix<double,N,1> KK_min_, Eigen::Matrix<double,N,1> KK_max_){
    KK_min.fill(0);
    KK_max.fill(0);
    for (int i = 0; i < N; ++i) {
      KK_min(i,i) = KK_min_[i];
      KK_max(i,i) = KK_max_[i];
    }
  }

  inline void computeKG(std::vector<Eigen::Matrix<double,6,N>> dJ_dq[], const Eigen::Matrix<double,N,1>& F){
    for (int i = 0; i < N; ++i) {
      KG.col(i) = dJ_dq[i].transpose() * F;
    }
  }

  inline void computeKA(const Eigen::Matrix<double,6,6>& Dc_hat, const Eigen::Matrix<double,6,N>& J, const Eigen::Matrix<double,6,N>& dJ){
    KA = J.transpose() * Dc_hat * dJ;
  }

  void computeKI(const Eigen::Matrix<double,6,6>& Dc_hat, const Eigen::Matrix<double,6,N>& J, const Eigen::Matrix<double,6,N>& dJ, Eigen::Matrix<double,6,N> dJ_dq[], const Eigen::Matrix<double,N,1>& F){
    for (int i = 0; i < N; ++i) {
      KG.col(i) = dJ_dq[i].transpose() * F;
    }
    KA = J.transpose() * Dc_hat * dJ;
    Eigen::Matrix<double,N,N> KGA = KG + KA;

    KI_max = maxGEV(KGA, KK_max) * KK_max;
    KI_min = minGEV(KGA, KK_min) * KK_min;
  }

  void computeKI(const Eigen::Matrix<double,6,6>& Dc_hat, const Eigen::Matrix<double,6,N>& J, const Eigen::Matrix<double,6,N>& dJ){
    KA = J.transpose() * Dc_hat * dJ;

    KI_max = maxGEV(KA, KK_max) * KK_max;
    KI_min = minGEV(KA, KK_min) * KK_min;
  }

  double maxGEV(const Eigen::Matrix<double,N,N>& A_, const Eigen::Matrix<double,N,N>& B){
    Eigen::Matrix<double,N,N> A = A_;
    if(A.determinant() == 0){
      A = A + Eigen::Matrix<double,N,N>::Identity() * 1e-5;
    }
    double x = std::numeric_limits<double>::min();
    ges.compute(A,B,false);
    Eigen::Matrix<double,N,1> X = ges.eigenvalues().real();
    for (int i=0; i<N; ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::max(X[i], x);
      }
    }
    return x;
  }

  double minGEV(const Eigen::Matrix<double,N,N>& A_, const Eigen::Matrix<double,N,N>& B){
    Eigen::Matrix<double,N,N> A = A_;
    if(A.determinant() == 0){
      A = A + Eigen::Matrix<double,N,N>::Identity() * 1e-5;
    }
    double x = std::numeric_limits<double>::max();
    ges.compute(A,B,false);
    Eigen::Matrix<double,N,1> X = ges.eigenvalues().real();
    for (int i=0; i<N; ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::min(X[i], x);
      }
    }
    return x;
  }

  template <typename M_type = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>>
  double minGEV(M_type A, M_type B){
    if(A.determinant() == 0){
      A = A + Eigen::MatrixXd::Identity(A.rows(),A.cols()) * 1e-5;
    }
    double x = std::numeric_limits<double>::max();

    gesDD.compute(A,B,false);
    Eigen::Matrix<double,Eigen::Dynamic,1> X = gesDD.eigenvalues().real();
//    std::cout << "X  " << X.transpose() <<std::endl;s
    for (int i=0; i<X.size(); ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::min(X[i], x);
      }
    }
    return x;
  }

  void computeCcLimit(const Eigen::Matrix<double,6,N>& J){
    double epsilon = 1e-3;

    Eigen::Matrix<double,N,N> KK_max_inv;
    Eigen::Matrix<double,N,N> KK_min_inv;
    KK_max_inv.fill(0);
    KK_min_inv.fill(0);

    for (int i=0; i<N; ++i) {
      if(KK_min(i,i) - KI_min(i,i) < epsilon){
        KK_max_inv(i,i) = 1.0 / epsilon;
      }else{
        KK_max_inv(i,i) = 1 / (KK_min(i,i) - KI_min(i,i));
      }
      if(KK_max(i,i) - KI_max(i,i) < epsilon + 1 / KK_max_inv(i,i)){
        KK_min_inv(i,i) = KK_max_inv(i,i) / (epsilon * KK_max_inv(i,i) + 1.0);
      }else{
        KK_min_inv(i,i) = 1 / (KK_max(i,i) - KI_max(i,i));
      }
    }

    Cc_max = J * KK_max_inv * J.transpose() * Mc * Uci.back();
    Cc_min = J * KK_min_inv * J.transpose() * Mc * Uci.back();
    //    Cci_max.clear();
    Cci_min.clear();
    Cci.clear();
    //    Cci_max.push_back(Cc_max);
    Cci_min.push_back(Cc_min);
    HLmaxed = false;
    HLmined = false;

    //    std::cout << "&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&" << std::endl;
    //    std::cout << "Cc_min.inverse()\n" << Cc_min.inverse() <<std::endl;
    //    std::cout << "Cc_max.inverse()\n" << Cc_max.inverse() <<std::endl;
  }

  void computeAcLimit(const Eigen::Matrix<double,6,N>& J){
    double epsilon = 1e-4;
    Eigen::Matrix<double,N,N> KD_max_inv;
    Eigen::Matrix<double,N,N> KD_min_inv;
    KD_max_inv.fill(0);
    KD_min_inv.fill(0);

    for (int i=0; i<N; ++i) {
      if(KD_min(i,i) < epsilon){
        KD_max_inv(i,i) = 1.0 / epsilon;
      }else{
        KD_max_inv(i,i) = 1 / KD_min(i,i);
      }

      if(KD_max(i,i) < epsilon + KD_min(i,i)){
        KD_min_inv(i,i) = 1 / (epsilon + KD_min(i,i));
      }else{
        KD_min_inv(i,i) = 1 / KD_max(i,i);
      }
    }

    Ac_max = J * KD_max_inv * J.transpose() * Mc * Uci.back();
    Ac_min = J * KD_min_inv * J.transpose() * Mc * Uci.back();

    //    Ac_max = J * KD_max_inv * J.transpose();
    //    Ac_min = J * KD_min_inv * J.transpose();
    //    Aci_max.clear();
    Aci_min.clear();
    Aci.clear();
    //    Aci_max.push_back(Ac_max);
    Aci_min.push_back(Ac_min);
    DLmaxed = false;
    DLmined = false;

    //    std::cout << "&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&" << std::endl;
    //    std::cout << "KD_max_inv\n" << KD_max_inv <<std::endl;
    //    std::cout << "KD_min_inv\n" << KD_min_inv <<std::endl;

    //    std::cout << "J * KD_max_inv * J.transpose() * Mc\n" << J * KD_max_inv * J.transpose() * Mc <<std::endl;
    //    std::cout << "J * KD_min_inv * J.transpose() * Mc\n" << J * KD_min_inv * J.transpose() * Mc <<std::endl;
    //    std::cout << "Mc\n" << Mc <<std::endl;
    //    std::cout << "Uci.back()\n" << Uci.back() <<std::endl;
    //    std::cout << "Ac_min\n" << Ac_min <<std::endl;
    //    std::cout << "Ac_max\n" << Ac_max <<std::endl;
    //    std::cout << "Ac_min.inverse()\n" << Ac_min.inverse() <<std::endl;
    //    std::cout << "Ac_max.inverse()\n" << Ac_max.inverse() <<std::endl;
  }

  void computeUcLimit(const Eigen::Matrix<double,6,N> J){
    Eigen::Matrix<double,N,N> INN = Eigen::Matrix<double,N,N>::Identity();
    Eigen::Matrix<double,6,N> temp = J * Mq.inverse() * J.transpose() * pseudo_inverse(J).transpose();

    Uc_max = temp * (KF_max + INN) * J.transpose();
    Uc_min = temp * (KF_min + INN) * J.transpose();
    //    Uci_max.clear();
    Uci_min.clear();
    Uci.clear();
    //    Uci_max.push_back(Uc_max);
    Uci_min.push_back(Uc_min);
    //    Hc_min = Uc_max.inverse();
    Hc_min = Uc_max.inverse();
    Hc_max = Uc_min.inverse();
    KLmaxed = false;
    KLmined = false;

    //    std::cout << "&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&" << std::endl;
    //    std::cout << "Hc_min\n" << Hc_min << std::endl;
    //    std::cout << "Hc_max\n" << Hc_max << std::endl;
    //    std::cout << "(J * Mq.inverse() * J.transpose()).inverse()\n" << (J * Mq.inverse() * J.transpose()).inverse() << std::endl;
    //    std::cout << "KF_max + INN" << KF_max + INN << std::endl;
    //    std::cout << "KF_min + INN" << KF_min + INN << std::endl;

  }

  Impedance6_Parameters getImpc_noLimit(Hierarchical_Screw3_Impedance& HSI, Jacobian<N,6>& J, Eigen::Matrix<double,N,N>& Mq_, Eigen::Matrix<double,6,6>& Mc_, Eigen::Matrix<double,6,1>& Fe, std::stringstream& dataStream, int dim){

    computeUcLimit(J.J());

    limitMinH_unidimension(HSI);
    computeHc_unidimension(HSI);

    HSI.imp_hat.D = HSI.getDc();

    HSI.imp_hat.K = HSI.getKc();

    limitFe_QP(HSI, Fe, dataStream, dim);

    return HSI.imp_hat;
  }

  Impedance6_Parameters limit(Hierarchical_Screw3_Impedance& HSI, Jacobian<N,6>& J, Eigen::Matrix<double,N,N>& Mq_, Eigen::Matrix<double,6,6>& Mc_, Eigen::Matrix<double,6,1>& Fe, std::stringstream& dataStream, int dim){
    Mq = Mq_;
    Mc = Mc_;

    computeUcLimit(J.J());

//    limitMinH(HSI);
    limitMinH_unidimension(HSI);
//    computeHc(HSI);
    computeHc_unidimension(HSI);

    computeAcLimit(J.J());
    //    if(softDLimit) limitMinDc(HSI);
    limitMaxD(HSI,dataStream);
    computeDc(HSI);

    computeKI(HSI.imp_hat.D, J.J(), J.dJ());
    computeCcLimit(J.J());
    //    if(softKLimit) limitMinKs(HSI);
    limitMaxK(HSI);
    computeKc(HSI);

//    limitFe(HSI, Fe);
    limitFe_QP(HSI, Fe, dataStream, dim);

    return HSI.imp_hat;
  }


  Impedance6_Parameters limit_KD(Hierarchical_Screw3_Impedance& HSI, Jacobian<N,6>& J, Eigen::Matrix<double,N,N>& Mq_, Eigen::Matrix<double,6,6>& Mc_, Eigen::Matrix<double,6,1>& Fe, std::stringstream& dataStream){
    Mq = Mq_;
    Mc = Mc_;

    computeUcLimit(J.J());
    HSI.imp_hat.H = Mc;
    Uci.push_back(pseudo_inverse(Mc));
    computeAcLimit(J.J());
    //    if(softDLimit) limitMinDc(HSI);

    limitMaxD(HSI,dataStream);
    computeDc(HSI);

    computeKI(HSI.imp_hat.D, J.J(), J.dJ());
    computeCcLimit(J.J());
    //    if(softKLimit) limitMinKs(HSI);

    limitMaxK(HSI);
    computeKc(HSI);

    return HSI.imp_hat;
  }

  //private:

  void limitMaxK(Hierarchical_Screw3_Impedance& HSI){
    double epsilon = 1e-2;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_max;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Csi_min;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;

    HSI.imp_hat.K.fill(0);
    for (int i = HSI.H_num-1; i>=0; --i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{
        HSI.SI_v[i].Ks_Lmaxed.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Ksi.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        if(KLmined){
          Ksi = HSI.SI_v[i].Ks_Lmined;
        }else{
          Ksi = HSI.SI_v[i].getKs();
        }

        Ksi_max.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Csi_min.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Csi_min = HSI.SI_v[i].getW().transpose() * Cci_min.back() * HSI.SI_v[i].getW();
        Ksi_max = pseudo_inverse(Csi_min);

        esDD.compute(Ksi_max);
        for (int i =0;i < Ksi_max.rows();++i) {
          if(esDD.eigenvalues().real()[i] < -1000){
            Ksi_max -= 2 * esDD.eigenvectors().real().col(i) * esDD.eigenvalues().real()[i] * esDD.eigenvectors().real().col(i).transpose();
          }
        }


        bool flag = false;

        while(flag == false){
          flag = true;
          esDD.compute(Ksi_max);
          for (int i =0;i < Ksi_max.rows();++i) {
            if(esDD.eigenvalues().real()[i] < -1000){
              flag = false;
              Ksi_max -= 2 * esDD.eigenvectors().real().col(i) * esDD.eigenvalues().real()[i] * esDD.eigenvectors().real().col(i).transpose();
            }
          }
        }

        HSI.SI_v[i].Ks_Lmaxed = SIL.maxLimit(HSI.SI_v[i].KLimitMethod, Ksi, Ksi_max, HSI.SI_v[i].BK_max);

        epsilon_M.setIdentity(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M = epsilon_M * epsilon;

        HSI.SI_v[i].Ks_Lmaxed = SIL.minLimit(eigenvalue_direction, HSI.SI_v[i].Ks_Lmaxed, epsilon_M, HSI.SI_v[i].BK_min);

        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ai;
        Ai = (HSI.SI_v[i].Ks_Lmaxed).inverse() - Csi_min;
        epsilon_M.setIdentity(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M = epsilon_M * 1e-9;
        //        std::cout << "Ai  " <<std::endl;
        Ai = SIL.minLimit(eigenvalue_direction, Ai, epsilon_M, HSI.SI_v[i].BK_min);
        Ai = Ai.inverse();
        Cci_min.push_back(Cci_min.back() + Cci_min.back() * HSI.SI_v[i].getW() * Ai * HSI.SI_v[i].getW().transpose() * Cci_min.back());

//                std::cout << "&&&&&&&&&&&&&  " << i  << "  &&&&&&&&&&&&&" << std::endl;
//                std::cout << "epsilon_M\n" << epsilon_M << std::endl;
//                std::cout << "Ksi_max\n" << Ksi_max << std::endl;
//                std::cout << "Ksi\n" << Ksi << std::endl;
//                std::cout << "HSI.SI_v[i].Ks_Lmaxed\n" << HSI.SI_v[i].Ks_Lmaxed << std::endl;
//                std::cout << "Cci_min.back().inverse()\n" << Cci_min.back().inverse() << std::endl;
      }
    }
    KLmaxed = true;
  }

  void limitMaxD(Hierarchical_Screw3_Impedance& HSI, std::stringstream& dataStream){

    double epsilon = 1e-3;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_max;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Asi_min;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;

    //    std::cout << "Aci_min[0].inverse()\n" << Aci_min.back().inverse() << std::endl;

    HSI.imp_hat.D.fill(0);
    for (int i = HSI.H_num-1; i>=0; --i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{
        HSI.SI_v[i].Ds_Lmaxed.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Dsi.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        if(DLmined){
          Dsi = HSI.SI_v[i].Ds_Lmined;
        }else{
          Dsi = HSI.SI_v[i].getDs();
        }

        Dsi_max.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Asi_min.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Asi_min = HSI.SI_v[i].getW().transpose() * Aci_min.back() * HSI.SI_v[i].getW();
        Dsi_max = pseudo_inverse(Asi_min);

        bool flag = false;

        while(flag == false){
          flag = true;
          esDD.compute(Dsi_max);
          for (int i =0;i < Dsi_max.rows();++i) {
            if(esDD.eigenvalues().real()[i] < -1000){
              flag = false;
              Dsi_max -= 2 * esDD.eigenvectors().real().col(i) * esDD.eigenvalues().real()[i] * esDD.eigenvectors().real().col(i).transpose();
            }
          }
        }

        HSI.SI_v[i].Ds_Lmaxed = SIL.maxLimit(HSI.SI_v[i].DLimitMethod, Dsi, Dsi_max, HSI.SI_v[i].BD_max);

        epsilon_M.setIdentity(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M = epsilon_M * epsilon;

        HSI.SI_v[i].Ds_Lmaxed = SIL.minLimit(eigenvalue_direction, HSI.SI_v[i].Ds_Lmaxed, epsilon_M, HSI.SI_v[i].BD_min);
//        std::cout << "HSI.SI_v[i].Ds_Lmaxed 2\n" << HSI.SI_v[i].Ds_Lmaxed << std::endl;

        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Bi;

        Bi = (HSI.SI_v[i].Ds_Lmaxed).inverse() - Asi_min;
        epsilon_M.setIdentity(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M = epsilon_M * 1e-7;
        //        std::cout << "Bi " <<std::endl;
        Bi = SIL.minLimit(eigenvalue_direction, Bi, epsilon_M, HSI.SI_v[i].BD_min);
        Bi = Bi.inverse();
        Aci_min.push_back(Aci_min.back() + Aci_min.back()* HSI.SI_v[i].getW() * Bi * HSI.SI_v[i].getW().transpose() * Aci_min.back());

//                std::cout << "&&&&&&&&&&&&&  " << i  << "  &&&&&&&&&&&&&" << std::endl;
//                std::cout << "epsilon_M\n" << epsilon_M << std::endl;
//                std::cout << "Dsi_max\n" << Dsi_max << std::endl;
//                std::cout << "Dsi\n" << Dsi << std::endl;
//                std::cout << "HSI.SI_v[i].Ds_Lmaxed\n" << HSI.SI_v[i].Ds_Lmaxed << std::endl;
//                std::cout << "Aci_min.back().inverse()\n" << Aci_min.back().inverse() << std::endl;

      }
    }
    DLmaxed = true;
  }

  void limitMinH(Hierarchical_Screw3_Impedance& HSI){
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_min;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Usi_max;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;

    for (int i = HSI.H_num-1; i>=0; --i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{
        HSI.SI_v[i].Hs_Lmined.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Hsi.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        if(HLmaxed){
          Hsi = HSI.SI_v[i].Hs_Lmaxed;
        }else{
          Hsi = HSI.SI_v[i].getHs();
        }

        Hsi_min.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Usi_max.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        epsilon_M.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        Usi_max = HSI.SI_v[i].getW().transpose() * Uc_max * HSI.SI_v[i].getW();
        Hsi_min = Usi_max.inverse();

        bool flag = false;

        while(flag == false){
          flag = true;
          esDD.compute(Hsi_min);
          for (int i =0;i < Hsi_min.rows();++i) {
            if(esDD.eigenvalues().real()[i] < -1000){
              flag = false;
              Hsi_min -= 2 * esDD.eigenvectors().real().col(i) * esDD.eigenvalues().real()[i] * esDD.eigenvectors().real().col(i).transpose();
            }
          }
        }

        HSI.SI_v[i].Hs_Lmined = SIL.minLimit(HSI.SI_v[i].HLimitMethod, Hsi, Hsi_min, HSI.SI_v[i].BH_min);
      }
                          std::cout << "&&&&&&&&&&&&&  " << i  << "  &&&&&&&&&&&&&" << std::endl;
                          std::cout << "Hc_min\n" << Hc_min << std::endl;
                          std::cout << "Hsi_min\n" << Hsi_min << std::endl;
                          std::cout << "Hsi\n" << Hsi << std::endl;
                          std::cout << "HSI.SI_v[i].Hs_Lmined\n" << HSI.SI_v[i].Hs_Lmined << std::endl;

    }
    HLmined = true;
  }

  void limitMinH_unidimension(Hierarchical_Screw3_Impedance& HSI){
    double Hsi;
    double Hsi_min;
    double Usi_max;

    for (int i = HSI.H_num-1; i>=0; --i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{
        HSI.SI_v[i].Hs_Lmined.resize(HSI.SI_v[i].getNum(), HSI.SI_v[i].getNum());
        HSI.SI_v[i].Hs_Lmined.setZero();
//                        std::cout << "&&&&&&&&&&&&&  " << i  << "  &&&&&&&&&&&&&" << std::endl;
        for (int j = HSI.SI_v[i].getNum()-1; j>=0; --j) {
          if(HLmaxed){
            Hsi = HSI.SI_v[i].Hs_Lmaxed(j,j);
          }else{
            Hsi = HSI.SI_v[i].getHsi(j);
          }

          Usi_max = HSI.SI_v[i].getWi(j).transpose() * Uc_max * HSI.SI_v[i].getWi(j);
          Hsi_min = 1 / Usi_max;

          if(Hsi < Hsi_min){
            HSI.SI_v[i].Hs_Lmined(j,j) = Hsi_min;
          }else{
            HSI.SI_v[i].Hs_Lmined(j,j) = Hsi;
          }
//                              std::cout << "HSI.SI_v[i].getWi(j).transpose()\n" << HSI.SI_v[i].getWi(j).transpose() << std::endl;
//                              std::cout << "[" << j <<"]  " << "  Hsi_min  " << Hsi_min << "  Hsi " << Hsi <<  "  Hs_Lmined  " << HSI.SI_v[i].Hs_Lmined << std::endl;
        }
      }
    }
    HLmined = true;
  }

  Eigen::Matrix<double, 6, 1> limitFe(Hierarchical_Screw3_Impedance& HSI, Eigen::Matrix<double, 6, 1> Fe){
    double Fsi;
    for (int i = 0; i<HSI.H_num; ++i) {
      for (int j = 0; j<HSI.SI_v[i].getNum(); ++j) {
        Fsi = pseudo_inverse(HSI.SI_v[i].getWi(j)) * Fe;
        double Fsi_limited = HSI.SI_v[i].limitFs(j,Fsi);
        Fe = Fe + HSI.SI_v[i].getWi(j) * (Fsi_limited - Fsi);
      }
    }
    HSI.imp_hat.Fi = Fe;
    return Fe;
  }

  Eigen::Matrix<double, 6, 1> limitFe_QP(Hierarchical_Screw3_Impedance& HSI, Eigen::Matrix<double, 6, 1> Fe, std::stringstream& dataStream, int dim){
//    double dim = 0;

//    for (int i = 1;i<HSI.H_num;++i) {
//      dim += HSI.SI_v[i].getNum();
//    }

    QP_Param p(dim,6);
    QP_Slover slover(dim,6);
    Eigen::Matrix<double,6,6> H = Eigen::Matrix<double,6,6>::Identity();
//    H(3,3) = 25;
//    H(4,4) = 25;
//    H(5,5) = 25;
    Eigen::Matrix<double,6,1> g = - H * Fe;
    p.setMin(H, g);

    for (int i=0;i<3;++i) {
      p.addST(std::min(-1.0,Fe[i]),std::max(1.0,Fe[i]));
    }

    for (int i=3;i<6;++i) {
      p.addST(std::min(-0.1,Fe[i]),std::max(0.1,Fe[i]));
    }

//    p.addST(50);
//    p.addST(50);
//    p.addST(50);
//    p.addST(6);
//    p.addST(6);
//    p.addST(6);

    int num = 0;
    for (size_t i=1; i<HSI.H_num; ++i) {
      for (size_t j=0; j<HSI.SI_v[i].getNum(); ++j) {
        Eigen::Matrix<double,6,1> W = HSI.SI_v[i].getWi(j);
        double lamda = W.transpose() * W;
        if(lamda < 1e-12){
          lamda = 1e-12;
        }
        if(std::abs(lamda - 1.0) < 1e-6 && W.head(3).norm() < 1e-3){
          p.addST(1 / lamda * W, std::min(HSI.SI_v[i].getFsni(j),-0.1), std::max(HSI.SI_v[i].getFspi(j),0.1));
        }else{
          p.addST(1 / lamda * W, std::min(HSI.SI_v[i].getFsni(j),-1.0), std::max(HSI.SI_v[i].getFspi(j),1.0));
        }
        num++;
      }
    }
    while(num < dim){
      Eigen::Matrix<double,6,1> temp;
      temp.setZero();
      temp[0] = 1;
      p.addST(temp, -100, 100);
      num++;
    }

    HSI.imp_hat.Fi = slover.slover(qp, p);

//    dataStream << "&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&&" <<std::endl;
//    p.cout(dataStream);


//    QP_Slover slover2(dim,6);

//    dataStream << "slover2 opt  " << slover.slover(p).transpose()<<std::endl;

    return HSI.imp_hat.Fi;
  }

  Eigen::Matrix<double, 6, 6> computeHc(Hierarchical_Screw3_Impedance& HSI){
    double epsilonH = 5e-2;

    Uci.clear();
    Eigen::Matrix<double, 6, 6> Hc_init = SIL.minLimitEigenvalue(HSI.Hc_init, Hc_min);
    HSI.imp_hat.H = Hc_init + Eigen::Matrix<double,6,6>::Identity() * epsilonH;
    Uci.push_back(HSI.imp_hat.H.inverse());

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Upi, Hpi, Hsi;

    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{
        if(HLmined){
          Hsi = HSI.SI_v[i].Hs_Lmined;
        }else{
          Hsi = HSI.SI_v[i].getHs();
        }
        Upi = HSI.SI_v[i].getW().transpose() * Uci.back() * HSI.SI_v[i].getW();
        Hpi = Upi.inverse();
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Yi;
        double lamdaci = minGEV(Hpi, Hsi);
        if(lamdaci < epsilonH){
          lamdaci = epsilonH;
        }
        Yi = (-1/(1-lamdaci) * Hsi.inverse() - Upi).inverse();

        //        Yi = Hpi * (Hsi.inverse() - Upi) * Hpi;
//        Yi = pseudo_inverse(Upi * pseudo_inverse(Hsi.inverse() - Upi) * Upi);
        Uci.push_back(Uci.back() + Uci.back() * HSI.SI_v[i].getW() * Yi * HSI.SI_v[i].getW().transpose() * Uci.back());
//                std::cout << "############  " << i  << "  ############" << std::endl;
//                std::cout << "lamdaci\n" << lamdaci << std::endl;
//                std::cout << "Yi\n" << Yi << std::endl;
//                std::cout << "Hpi\n" << Hpi << std::endl;
//                std::cout << "Upi\n" << Upi << std::endl;
//                std::cout << "Hsi\n" << Hsi << std::endl;
//                std::cout << "Hsi.inverse\n" << Hsi.inverse() << std::endl;
//                auto temp = *(Uci.end()-2);
//                std::cout << "*(Uci.end()-2).inverse()\n" << temp.inverse() << std::endl;
//                std::cout << "Uci.back().inverse()\n" << Uci.back().inverse() << std::endl;
      }
    }
    HSI.imp_hat.H = Uci.back().inverse();
    return HSI.imp_hat.H;
  }

  Eigen::Matrix<double, 6, 6> computeHc_unidimension(Hierarchical_Screw3_Impedance& HSI){
    double epsilonH = 1e-4;

    Uci.clear();
    Eigen::Matrix<double, 6, 6> Hc_init = SIL.minLimitEigenvalue(HSI.Hc_init, Hc_min);

    //    std::cout << "HSI.Hc_init\n" << HSI.Hc_init << std::endl;
    //    std::cout << "HSI.Hc_init.eigenvalues  \n" << es66.compute(HSI.Hc_init).eigenvalues().transpose() << std::endl;
    //    std::cout << "HSI.Hc_init.eigenvector  \n" << es66.compute(HSI.Hc_init).eigenvectors().transpose() << std::endl;
    //    std::cout << "Hc_min\n" << Hc_min << std::endl;
    //    std::cout << "Hc_min.eigenvalues  \n" << es66.compute(Hc_min).eigenvalues().transpose() << std::endl;
    //    std::cout << "Hc_min.eigenvector  \n" << es66.compute(Hc_min).eigenvectors().transpose() << std::endl;
    //    std::cout << "Hc_init\n" << Hc_init << std::endl;
    //    std::cout << "Hc_init.eigenvalues  \n" << es66.compute(Hc_init).eigenvalues().transpose() << std::endl;
    //    std::cout << "Hc_init.eigenvector  \n" << es66.compute(Hc_init).eigenvectors().transpose() << std::endl;

    HSI.imp_hat.H = Hc_init + Eigen::Matrix<double,6,6>::Identity() * epsilonH;
    Uci.push_back(HSI.imp_hat.H.inverse());

    double Upi, Hpi, Hsi, Yi;

    for (int i = 0; i<HSI.H_num; ++i) {
//            std::cout << "############  " << i  << "  ############" << std::endl;
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{
        for (int j = 0; j<HSI.SI_v[i].getNum(); ++j) {
          if(HLmined){
            Hsi = HSI.SI_v[i].Hs_Lmined(j,j);
          }else{
            Hsi = HSI.SI_v[i].getHsi(j);
          }
          Upi = HSI.SI_v[i].getWi(j).transpose() * Uci.back() * HSI.SI_v[i].getWi(j);
          Hpi = 1 / Upi;
          Yi = Hpi * (1 / Hsi - Upi) * Hpi;
          Uci.push_back(Uci.back() + Uci.back() * HSI.SI_v[i].getWi(j) * Yi * HSI.SI_v[i].getWi(j).transpose() * Uci.back());

//                    std::cout << "HSI.SI_v[i].getWi(j).transpose()\n" << HSI.SI_v[i].getWi(j).transpose() << std::endl;
//                    std::cout << "[" << j <<"]  " << "  Hpi  " << Hpi << "  Upi  " << Upi << "  Hsi " << Hsi << std::endl;
//                    auto Hci = Uci.back().inverse();
//                    std::cout << "Hci\n" << Hci << std::endl;
//                    std::cout << "Hci.eigenvalues  \n" << es66.compute(Hci).eigenvalues().transpose() << std::endl;
        }
      }
    }
    HSI.imp_hat.H = Uci.back().inverse();
    return HSI.imp_hat.H;
  }

  Eigen::Matrix<double, 6, 6> computeDc(Hierarchical_Screw3_Impedance& HSI){
    double epsilonD = 1e-1;

    Aci.clear();
    HSI.imp_hat.D = HSI.Dc_init + Eigen::Matrix<double,6,6>::Identity() * epsilonD;
    Aci.push_back(HSI.imp_hat.D.inverse());

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Api, Dpi, Dsi;
//    std::cout << "Aci[0].inverse()\n" << Aci[0].inverse() << std::endl;
    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{

        if(DLmaxed){
          Dsi = HSI.SI_v[i].Ds_Lmaxed;
        }else{
          Dsi = HSI.SI_v[i].getDs();
        }
        Api = HSI.SI_v[i].getW().transpose() * Aci.back() * HSI.SI_v[i].getW();
        Dpi = Api.inverse();
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Bi;

        double lamdaci = minGEV(Dpi, Dsi);
        if(lamdaci < epsilonD){
          lamdaci = epsilonD;
        }
        Bi = (-1/(1-lamdaci) * Dsi.inverse() - Api).inverse();
        Aci.push_back(Aci.back() + Aci.back() * HSI.SI_v[i].getW() * Bi * HSI.SI_v[i].getW().transpose() * Aci.back());

//          std::cout << "Api\n" << Api << "\n";
//          std::cout << "Dpi\n" << Dpi << "\n";
//          std::cout << "esDD.compute(Dpi).eigenvalues()\n" << esDD.compute(Dpi).eigenvalues().real().transpose() << "\n";
//          std::cout << "Bi\n" << Bi << "\n";
////          std::cout << "Dsi\n" << Dsi << "\n";
//          std::cout << "HSI.SI_v[i].Ds_Lmaxed\n" << HSI.SI_v[i].Ds_Lmaxed << "\n";
//          std::cout << "Aci.back().inverse()\n" << Aci.back().inverse() << std::endl;
//          std::cout << "esDD.compute(Aci.back()).eigenvalues()\n" << esDD.compute(Aci.back()).eigenvalues().real().transpose() << std::endl;


        if(std::abs(Aci.back().inverse()(3,3)) > 50){
          rclcpp::shutdown();
          std::cout << "############  " << i  << "  ############" << "\n";

          std::cout << "Api\n" << Api << "\n";
          std::cout << "esDD.compute(Api).eigenvalues()\n" << esDD.compute(Api).eigenvalues().real().transpose() << "\n";
          std::cout << "Bi\n" << Bi << "\n";
          std::cout << "esDD.compute(Bi).eigenvalues()\n" << esDD.compute(Bi).eigenvalues().real().transpose() << "\n";
          std::cout << "Dpi\n" << Dpi << "\n";
          std::cout << "esDD.compute(Dpi).eigenvalues()\n" << esDD.compute(Dpi).eigenvalues().real().transpose() << "\n";
//          std::cout << "Dsi\n" << Dsi << "\n";
          std::cout << "HSI.SI_v[i].Ds_Lmaxed\n" << HSI.SI_v[i].Ds_Lmaxed << "\n";
          auto temp = *(Aci.end()-2);
          std::cout << "*(Aci.end()-2).inverse()\n" << temp.inverse() << std::endl;
          std::cout << "esDD.compute((Aci.end()-2))\n" << esDD.compute(temp).eigenvalues().real().transpose() << std::endl;
          std::cout << "Aci.back() * HSI.SI_v[i].getW() * Bi * HSI.SI_v[i].getW().transpose() * Aci.back()\n" << Aci.back() * HSI.SI_v[i].getW() * Bi * HSI.SI_v[i].getW().transpose() * Aci.back() << std::endl;
          std::cout << "esDD.compute(Aci.back() * HSI.SI_v[i].getW() * Bi * HSI.SI_v[i].getW().transpose() * Aci.back()).eigenvalues()\n" << esDD.compute(Aci.back() * HSI.SI_v[i].getW() * Bi * HSI.SI_v[i].getW().transpose() * Aci.back()).eigenvalues().real().transpose() << std::endl;
          std::cout << "Aci.back().inverse()\n" << Aci.back().inverse() << std::endl;
          std::cout << "esDD.compute(Aci.back().inverse()).eigenvalues()\n" << esDD.compute(Aci.back().inverse()).eigenvalues().real().transpose() << "\n";
        }
      }
    }
    HSI.imp_hat.D = Aci.back().inverse();

    return HSI.imp_hat.D;
  }

  Eigen::Matrix<double, 6, 6> computeKc(Hierarchical_Screw3_Impedance& HSI){
    double epsilonK = 1e-1;

    Cci.clear();
    HSI.imp_hat.K = HSI.Kc_init + Eigen::Matrix<double,6,6>::Identity() * epsilonK;
    Cci.push_back(HSI.imp_hat.K.inverse());

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Cpi, Kpi, Ksi;

//        std::cout << "Cci[0].inverse()\n" << Cci[0].inverse() << std::endl;
    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else{

        if(KLmaxed){
          Ksi = HSI.SI_v[i].Ks_Lmaxed;
        }else{
          Ksi = HSI.SI_v[i].getKs();
        }
        Cpi = HSI.SI_v[i].getW().transpose() * Cci.back() * HSI.SI_v[i].getW();
        Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ai;
        //        Kpi = Cpi.inverse();
        ////        Ai = Kpi * (Ksi.inverse() - Cpi) * Kpi;
        Ai = pseudo_inverse(Cpi * pseudo_inverse(Ksi.inverse() - Cpi) * Cpi);
        Cci.push_back(Cci.back() + Cci.back() * HSI.SI_v[i].getW() * Ai * HSI.SI_v[i].getW().transpose() * Cci.back());

//                std::cout << "############  " << i  << "  ############" << std::endl;
//                std::cout << "Cpi\n" << Cpi << std::endl;
//                std::cout << "esDD.compute(Cpi).eigenvalues()\n" << esDD.compute(Cpi).eigenvalues().real().transpose() << std::endl;
//                std::cout << "Kpi\n" << Kpi << std::endl;
//                std::cout << "Ksi\n" << Ksi << std::endl;
//                std::cout << "Ai\n" << Ai << std::endl;
//        //        std::cout << "Ksi.inverse\n" << Ksi.inverse() << std::endl;
//                std::cout << "Cci.back().inverse()\n" << Cci.back().inverse() << std::endl;
      }
    }

    HSI.imp_hat.K = Cci.back().inverse();
    return HSI.imp_hat.K;
  }

  template <class MatT>
  Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> pseudo_inverse(const MatT& mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-8}) // choose appropriately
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
        //        singularValuesInv(i, i) = Scalar{0};
        singularValuesInv(i, i) = Scalar{1} / tolerance;
      }
    }
    return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
  }

};



/*
template<size_t N>
class Hierarchical_Screw3_Imp_Limit{
public:

  Eigen::Matrix<double,N,N> KK_max;
  Eigen::Matrix<double,N,N> KK_min;
  Eigen::Matrix<double,N,N> KD_max;
  Eigen::Matrix<double,N,N> KD_min;
  Eigen::Matrix<double,N,N> KF_max;
  Eigen::Matrix<double,N,N> KF_min;

  Eigen::Matrix<double,6,6> Cc_max;
  Eigen::Matrix<double,6,6> Cc_min;
  Eigen::Matrix<double,6,6> Ac_max;
  Eigen::Matrix<double,6,6> Ac_min;
  Eigen::Matrix<double,6,6> Uc_max;
  Eigen::Matrix<double,6,6> Uc_min;

  Eigen::Matrix<double,6,6> Hc_min;
  Eigen::Matrix<double,6,6> Hc_max;

  //  std::vector<Eigen::Matrix<double,6,6>> Cci_max;
  std::vector<Eigen::Matrix<double,6,6>> Cci_min;
  //  std::vector<Eigen::Matrix<double,6,6>> Aci_max;
  std::vector<Eigen::Matrix<double,6,6>> Aci_min;
  //  std::vector<Eigen::Matrix<double,6,6>> Uci_max;
  std::vector<Eigen::Matrix<double,6,6>> Uci_min;

  std::vector<Eigen::Matrix<double,6,6>> Cci;
  std::vector<Eigen::Matrix<double,6,6>> Aci;
  std::vector<Eigen::Matrix<double,6,6>> Uci;

  Eigen::Matrix<double,N,N> KG;
  Eigen::Matrix<double,N,N> KA;
  //  Eigen::Matrix<double,N,N> KU;
  Eigen::Matrix<double,N,N> KI_max;
  Eigen::Matrix<double,N,N> KI_min;

  //  Eigen::Matrix<double,N,N> DU;
  //  Eigen::Matrix<double,N,N> DI_max;
  //  Eigen::Matrix<double,N,N> DI_min;

  //  Eigen::Matrix<double,6,6> Kc_hat;
  //  Eigen::Matrix<double,6,6> Dc_hat;
  //  Eigen::Matrix<double,6,6> Hc_hat;

  Eigen::Matrix<double,N,N> Mq;
  Eigen::Matrix<double,6,6> Mc;
  Eigen::Matrix<double,6,6> Hcl;
  Eigen::Matrix<double,6,6> Ucl;
  //  Eigen::Matrix<double,N,N> Mq_inv;
  //  Eigen::Matrix<double,6,6> Mc_inv;
  //  Eigen::Matrix<double,N,N> Hj;
  //  Eigen::Matrix<double,6,6> Hc_W;

  //  Eigen::Matrix<double,6,6> Hc;
  //  Eigen::Matrix<double,6,6> Uc;
  //  Eigen::Matrix<double,6,6> Dc;
  //  Eigen::Matrix<double,6,6> Kc;
  //  Eigen::Matrix<double,6,6> Hc_r6;
  //  Eigen::Matrix<double,6,6> Dc_r6;
  //  Eigen::Matrix<double,6,6> Kc_r6;

  bool softHLimit = false;
  bool softDLimit = false;
  bool softKLimit = false;

  bool KLmaxed = false;
  bool DLmaxed = false;
  bool HLmaxed = false;
  bool KLmined = false;
  bool DLmined = false;
  bool HLmined = false;

  Eigen::GeneralizedEigenSolver<Eigen::Matrix<double,N,N>> ges;
  Eigen::GeneralizedEigenSolver<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> gesDD;
  Eigen::EigenSolver<Eigen::Matrix<double, 6, 6>> es66;
  Eigen::EigenSolver<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> esDD;

  Hierarchical_Screw3_Imp_Limit():ges(N){

  }

  void setKFLimit(Eigen::Matrix<double,N,N> KF_min_, Eigen::Matrix<double,N,N> KF_max_){
    KF_min = KF_min_;
    KF_max = KF_max_;
  }

  void setKDLimit(Eigen::Matrix<double,N,N> KD_min_, Eigen::Matrix<double,N,N> KD_max_){
    KD_min = KD_min_;
    KD_max = KD_max_;
  }

  void setKKLimit(Eigen::Matrix<double,N,N> KK_min_, Eigen::Matrix<double,N,N> KK_max_){
    KK_min = KK_min_;
    KK_max = KK_max_;
  }

  void setKFLimit(Eigen::Matrix<double,N,1> KF_min_, Eigen::Matrix<double,N,1> KF_max_){
    KF_min.fill(0);
    KF_max.fill(0);
    for (int i = 0; i < N; ++i) {
      KF_min(i,i) = KF_min_[i];
      KF_max(i,i) = KF_max_[i];
    }
  }

  void setKDLimit(Eigen::Matrix<double,N,1> KD_min_, Eigen::Matrix<double,N,1> KD_max_){
    KD_min.fill(0);
    KD_max.fill(0);
    for (int i = 0; i < N; ++i) {
      KD_min(i,i) = KD_min_[i];
      KD_max(i,i) = KD_max_[i];
    }
  }

  void setKKLimit(Eigen::Matrix<double,N,1> KK_min_, Eigen::Matrix<double,N,1> KK_max_){
    KK_min.fill(0);
    KK_max.fill(0);
    for (int i = 0; i < N; ++i) {
      KK_min(i,i) = KK_min_[i];
      KK_max(i,i) = KK_max_[i];
    }
  }

  inline void computeKG(std::vector<Eigen::Matrix<double,6,N>> dJ_dq[], const Eigen::Matrix<double,N,1>& F){
    for (int i = 0; i < N; ++i) {
      KG.col(i) = dJ_dq[i].transpose() * F;
    }
  }

  inline void computeKA(const Eigen::Matrix<double,6,6>& Dc_hat, const Eigen::Matrix<double,6,N>& J, const Eigen::Matrix<double,6,N>& dJ){
    KA = J.transpose() * Dc_hat * dJ;
  }

  void computeKI(const Eigen::Matrix<double,6,6>& Dc_hat, const Eigen::Matrix<double,6,N>& J, const Eigen::Matrix<double,6,N>& dJ, Eigen::Matrix<double,6,N> dJ_dq[], const Eigen::Matrix<double,N,1>& F){
    for (int i = 0; i < N; ++i) {
      KG.col(i) = dJ_dq[i].transpose() * F;
    }
    KA = J.transpose() * Dc_hat * dJ;
    Eigen::Matrix<double,N,N> KGA = KG + KA;

    KI_max = maxGEV(KGA, KK_max) * KK_max;
    KI_min = minGEV(KGA, KK_min) * KK_min;
  }

  void computeKI(const Eigen::Matrix<double,6,6>& Dc_hat, const Eigen::Matrix<double,6,N>& J, const Eigen::Matrix<double,6,N>& dJ){
    KA = J.transpose() * Dc_hat * dJ;

    KI_max = maxGEV(KA, KK_max) * KK_max;
    KI_min = minGEV(KA, KK_min) * KK_min;
  }

  void computeCcLimit(const Eigen::Matrix<double,6,N>& J){
    double epsilon = 1e-3;

    Eigen::Matrix<double,N,N> KK_max_inv;
    Eigen::Matrix<double,N,N> KK_min_inv;
    KK_max_inv.fill(0);
    KK_min_inv.fill(0);

    for (int i=0; i<N; ++i) {
      if(KK_min(i,i) - KI_min(i,i) < epsilon){
        KK_max_inv(i,i) = 1.0 / epsilon;
      }else{
        KK_max_inv(i,i) = 1 / (KK_min(i,i) - KI_min(i,i));
      }
      if(KK_max(i,i) - KI_max(i,i) < epsilon + 1 / KK_max_inv(i,i)){
        KK_min_inv(i,i) = KK_max_inv(i,i) / (epsilon * KK_max_inv(i,i) + 1.0);
      }else{
        KK_min_inv(i,i) = 1 / (KK_max(i,i) - KI_max(i,i));
      }
    }

    Cc_max = J * KK_max_inv * J.transpose() * Mc * Ucl;
    Cc_min = J * KK_min_inv * J.transpose() * Mc * Ucl;
    //    Cci_max.clear();
    Cci_min.clear();
    Cci.clear();
    //    Cci_max.push_back(Cc_max);
    Cci_min.push_back(Cc_min);
    HLmaxed = false;
    HLmined = false;
  }

  void computeAcLimit(const Eigen::Matrix<double,6,N>& J){
    double epsilon = 1e-4;
    Eigen::Matrix<double,N,N> KD_max_inv;
    Eigen::Matrix<double,N,N> KD_min_inv;
    KD_max_inv.fill(0);
    KD_min_inv.fill(0);

    for (int i=0; i<N; ++i) {
      if(KD_min(i,i) < epsilon){
        KD_max_inv(i,i) = 1.0 / epsilon;
      }else{
        KD_max_inv(i,i) = 1 / KD_min(i,i);
      }

      if(KD_max(i,i) < epsilon + KD_min(i,i)){
        KD_min_inv(i,i) = 1 / (epsilon + KD_min(i,i));
      }else{
        KD_min_inv(i,i) = 1 / KD_max(i,i);
      }
    }

    Ac_max = J * KD_max_inv * J.transpose() * Mc * Ucl;
    Ac_min = J * KD_min_inv * J.transpose() * Mc * Ucl;

    //    Ac_max = J * KD_max_inv * J.transpose();
    //    Ac_min = J * KD_min_inv * J.transpose();
    //    Aci_max.clear();
    Aci_min.clear();
    Aci.clear();
    //    Aci_max.push_back(Ac_max);
    Aci_min.push_back(Ac_min);
    DLmaxed = false;
    DLmined = false;
  }

  void computeUcLimit(const Eigen::Matrix<double,6,N> J, const Eigen::Matrix<double,N,6> J_MPInv){
    Eigen::Matrix<double,N,N> INN = Eigen::Matrix<double,N,N>::Identity();
    Eigen::Matrix<double,6,N> temp = J * Mq.inverse() * J.transpose() * J_MPInv.transpose();
    Uc_max = temp * (KF_max + INN) * J.transpose();
    Uc_min = temp * (KF_min + INN) * J.transpose();
    //    Uci_max.clear();
    Uci_min.clear();
    Uci.clear();
    //    Uci_max.push_back(Uc_max);
    Uci_min.push_back(Uc_min);
    //    Hc_min = Uc_max.inverse();
    Hc_min = pseudo_inverse(Uc_max,1e-6);
    Hc_max = pseudo_inverse(Uc_min,1e-6);
    KLmaxed = false;
    KLmined = false;
  }

  double minGEV(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> A, Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> B){
    if(A.determinant() == 0){
      A = A + Eigen::MatrixXd::Identity(A.rows(),A.cols()) * 1e-5;
    }
    double x = std::numeric_limits<double>::max();

    gesDD.compute(A,B,false);

    Eigen::Matrix<double,Eigen::Dynamic,1> X = gesDD.eigenvalues().real();
    for (int i=0; i<X.rows(); ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::min(X[i], x);
      }
    }
    return x;
  }

  double minGEV(const Eigen::Matrix<double,N,N>& A_, const Eigen::Matrix<double,N,N>& B){
    Eigen::Matrix<double,N,N> A = A_;
    if(A.determinant() == 0){
      A = A + Eigen::Matrix<double,N,N>::Identity() * 1e-5;
    }
    double x = std::numeric_limits<double>::max();
    ges.compute(A,B,false);
    Eigen::Matrix<double,N,1> X = ges.eigenvalues().real();
    for (int i=0; i<N; ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::min(X[i], x);
      }
    }
    return x;
  }

  double maxGEV(const Eigen::Matrix<double,N,N>& A_, const Eigen::Matrix<double,N,N>& B){
    Eigen::Matrix<double,N,N> A = A_;
    if(A.determinant() == 0){
      A = A + Eigen::Matrix<double,N,N>::Identity() * 1e-5;
    }
    double x = std::numeric_limits<double>::min();
    ges.compute(A,B,false);
    Eigen::Matrix<double,N,1> X = ges.eigenvalues().real();
    for (int i=0; i<N; ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::max(X[i], x);
      }
    }
    return x;
  }

  double maxGEV(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> A, Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> B){
    if(A.determinant() == 0){
      A = A + Eigen::MatrixXd::Identity(A.rows(),A.cols()) * 1e-5;
    }
    double x = std::numeric_limits<double>::min();
    gesDD.compute(A,B,false);
    Eigen::Matrix<double,Eigen::Dynamic,1> X = gesDD.eigenvalues().real();
    for (int i=0; i<X.rows(); ++i) {
      if(!std::isinf(X[i]) && !std::isnan(X[i])){
        x = std::max(X[i], x);
      }
    }
    return x;
  }

  Impedance6_Parameters limit(Hierarchical_Screw3_Impedance& HSI, Jacobian<N,6>& J, const Eigen::Matrix<double,N,N>& Mq_, const Eigen::Matrix<double,6,6>& Mc_, const Eigen::Matrix<double,N,1>& F_){
    Impedance6_Parameters impP;
    Mq = Mq_;
    Mc = Mc_;

    computeUcLimit(J.J());

    impP.H = limitHc(HSI);

    computeAcLimit(J.J());
    //    if(softDLimit) limitMinDc(HSI);
    impP.D = limitMaxDc(HSI);

    computeKI(HSI.imp_hat.D, J.J(), J.dJ());
    //    computeKI(J.J(), J.dJ(),J.dJ_dq(),F_);
    computeCcLimit(J.J());
    //    if(softKLimit) limitMinKs(HSI);
    impP.K = limitMaxKc(HSI);
  }

  //private:

  double limitMaxKs(Screw3 w, double Ksi){
    return limitMaxKs(w.S(), Ksi);
  }

  double limitMaxKs(Eigen::Matrix<double, 6, 1> w, double Ksi){
    double epsilon = 1e-2;
    double Ksi_max = 1 / (w.transpose() * Cci_min.back() * w);
    Ksi = std::min(Ksi, Ksi_max-epsilon);
    Ksi = std::max(Ksi, 0.0);
    //    Eigen::Matrix<double, 6, 1> ti = Cci_min.back() * w;
    double ai;
    if(Ksi_max - Ksi >= epsilon){
      ai = Ksi * Ksi_max / (Ksi_max - Ksi);
    }else{
      ai = Ksi * Ksi_max / epsilon;
    }

    Cci_min.push_back(Cci_min.back() + Cci_min.back() * w * ai *  w.transpose() * Cci_min.back());
    return Ksi;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMaxKs(Screw3_Impedance& SI){
    double epsilon = 1e-2;
    bool limit_success = false;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_max;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_error;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Cci;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;
    Ksi_error.resize(SI.getNum(),SI.getNum());
    Ksi.resize(SI.getNum(),SI.getNum());
    if(KLmined){
      Ksi = SI.Ks_Lmined;
    }else{
      Ksi = SI.getKs();
    }

    Ksi_max.resize(SI.getNum(),SI.getNum());
    Cci.resize(SI.getNum(),SI.getNum());
    epsilon_M.resize(SI.getNum(),SI.getNum());
    Cci = SI.getW().transpose() * Cci_min.back() * SI.getW();
    //    Ksi_max = Cci.inverse();
    Ksi_max = pseudo_inverse(Cci);
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;
    Ksi_error = Ksi_max - Ksi - epsilon_M;
    if(Ksi_error.eigenvalues().real().minCoeff() >= 0){
      limit_success = true;
    }

    Eigen::EigenSolver<Eigen::Matrix<double,Eigen::Dynamic, Eigen::Dynamic>> es(Cci);
    es.compute(Cci);
    std::cout << "*********************************" <<std::endl;
    std::cout <<"SI.getW()\n" <<  SI.getW() <<std::endl;
    std::cout <<" Cci_min.back()\n" <<  Cci_min.back() <<std::endl;
    std::cout <<" Cci_min.back().inverse()\n" <<  Cci_min.back().inverse() <<std::endl;
    std::cout <<"Cci.eigenvalues().real()\n" << es.eigenvalues().real() <<std::endl;
    std::cout <<"Cci.eigenvectors().real()\n" << es.eigenvectors().real() <<std::endl;
    std::cout <<"Cci\n" << Cci <<std::endl;
    std::cout <<"Ksi_max\n" << Ksi_max <<std::endl;
    std::cout <<"epsilon_M\n" << epsilon_M <<std::endl;
    std::cout <<"Ksi_error\n" << Ksi_error <<std::endl;
    std::cout <<"Ksi_max.eigenvalues().real()\n" << Ksi_max.eigenvalues().real()<<std::endl;
    std::cout <<"Ksi_error.eigenvalues().real()\n" << Ksi_error.eigenvalues().real() <<std::endl;


    double lamdaci, lamdaci_min;
    if(!limit_success){
      for (int i = 0; i<SI.BK_max.size(); ++i) {
        if(SI.BK_max[i].rows() != SI.BK_max[i].cols() || SI.BK_max[i].cols() != SI.getNum()){
          continue;
        }
        lamdaci = minGEV(Ksi_error, SI.BK_max[i]);
        lamdaci_min = -minGEV(Ksi, SI.BK_max[i]);
        if(lamdaci > 0){
          lamdaci = 0;
        }else if(lamdaci < lamdaci_min){
          lamdaci = lamdaci_min;
        }
        Ksi = Ksi + lamdaci * SI.BK_max[i];
        Ksi_error = Ksi_max - Ksi - epsilon_M;
        if(Ksi_error.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
      }
    }

    if(!limit_success){
      lamdaci = minGEV(Ksi_error, Ksi);
      lamdaci_min = -1.0;
      if(lamdaci > 0){
        lamdaci = 0;
      }else if(lamdaci < lamdaci_min){
        lamdaci = lamdaci_min;
      }
      Ksi = Ksi + lamdaci * Ksi;
      Ksi_error = Ksi_max - Ksi - epsilon_M;
    }
    double min_ev_Ksi = Ksi.eigenvalues().real().minCoeff();
    if(min_ev_Ksi < 0.0){
      Ksi += -min_ev_Ksi * Eigen::MatrixXd::Identity(SI.getNum(),SI.getNum());
      min_ev_Ksi = Ksi.eigenvalues().real().minCoeff();
    }

    //    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Tci = Cci_min.back() * SI.getW();
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ai;

    Ai =  ((Ksi + epsilon_M * epsilon_M).inverse() - Cci).inverse();

    //    Cci_min.push_back(Cci_min.back() + Tci * ai * Tci.transpose());

    Cci_min.push_back(Cci_min.back() + Cci_min.back() * SI.getW() * Ai * SI.getW().transpose() * Cci_min.back());

    std::cout <<"Ksi\n" << Ksi <<std::endl;
    std::cout << "Ai   \n" << Ai << std::endl;
    std::cout << "Cci_min.back()   \n" << Cci_min.back() << std::endl;
    std::cout << "SI.getW().transpose() * Cci_min.back() * SI.getW()   \n" << SI.getW().transpose() * Cci_min.back() * SI.getW() << std::endl;
    return Ksi;
  }

  void limitMaxKc(Hierarchical_Screw3_Impedance& HSI){
    HSI.imp_hat.K.fill(0);
    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else if(HSI.SI_v[i].getNum() == 1){
        HSI.SI_v[i].Ks_Lmaxed.resize(1,1);
        if(KLmined){
          HSI.SI_v[i].Ks_Lmaxed(0,0) = limitMaxKs(HSI.SI_v[i].getW(), HSI.SI_v[i].Ks_Lmined(0,0));
        }else{
          HSI.SI_v[i].Ks_Lmaxed(0,0) = limitMaxKs(HSI.SI_v[i].getW(), HSI.SI_v[i].getKs()(0,0));
        }
        HSI.imp_hat.K = HSI.imp_hat.K + HSI.SI_v[i].getW() * HSI.SI_v[i].Ks_Lmaxed(1,1) * HSI.SI_v[i].getW().transpose();
      }else{
        HSI.SI_v[i].Ks_Lmaxed.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        HSI.SI_v[i].Ks_Lmaxed = limitMaxKs(HSI.SI_v[i]);
        HSI.imp_hat.K = HSI.imp_hat.K + HSI.SI_v[i].getW() * HSI.SI_v[i].Ks_Lmaxed * HSI.SI_v[i].getW().transpose();
      }
    }
    KLmaxed = true;
  }

  double limitMaxDs(Screw3 w, double Dsi){
    return limitMaxDs(w.S(), Dsi);
  }

  double limitMaxDs(Eigen::Matrix<double, 6, 1> w, double Dsi){
    double epsilon = 1e-3;
    double Dsi_max = 1 / (w.transpose() * Aci_min.back() * w);
    Dsi = std::min(Dsi, Dsi_max-epsilon);
    Dsi = std::max(Dsi, 0.0);
    //    Eigen::Matrix<double, 6, 1> si = Aci_min.back() * w;
    double bi;
    if(Dsi_max - Dsi >= epsilon){
      bi = Dsi * Dsi_max / (Dsi_max - Dsi);
    }else{
      bi = Dsi * Dsi_max / epsilon;
    }

    std::cout << "*********************************" <<std::endl;
    std::cout << "Aci_min.back()\n" << Aci_min.back() <<std::endl;
    std::cout << "Aci_min.back().inverse()\n" << Aci_min.back().inverse() <<std::endl;

    //    Aci_min.push_back(Aci_min.back() + bi * si * si.transpose());
    Aci_min.push_back(Aci_min.back() + Aci_min.back() * w * bi  * w.transpose() * Aci_min.back());

    std::cout << "w  " << w.transpose() <<std::endl;
    std::cout << "Dsi_max  " << Dsi_max <<std::endl;
    std::cout << "Dsi  " << Dsi <<std::endl;
    std::cout << "bi  " << bi <<std::endl;
    std::cout << "Aci_min.back()\n" << Aci_min.back() <<std::endl;

    std::cout << "Aci_min.back().inverse()\n" << Aci_min.back().inverse() <<std::endl;
    return Dsi;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMaxDs(Screw3_Impedance& SI){
    double epsilon = 1e-3;
    bool limit_success = false;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_max;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_error;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Aci;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;
    Dsi_error.resize(SI.getNum(),SI.getNum());
    Dsi.resize(SI.getNum(),SI.getNum());
    if(DLmined){
      Dsi = SI.Ds_Lmined;
    }else{
      Dsi = SI.getDs();
    }
    Dsi_max.resize(SI.getNum(),SI.getNum());
    Aci.resize(SI.getNum(),SI.getNum());
    epsilon_M.resize(SI.getNum(),SI.getNum());
    Aci = SI.getW().transpose() * Aci_min.back() * SI.getW();
    //    Dsi_max = Aci.inverse();
    Dsi_max = pseudo_inverse(Aci);
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;
    Dsi_error = Dsi_max - Dsi - epsilon_M;

    Eigen::EigenSolver<Eigen::Matrix<double,Eigen::Dynamic, Eigen::Dynamic>> es(Aci);
    es.compute(Aci);
    std::cout << "*********************************" <<std::endl;
    std::cout <<"SI.getW()\n" <<  SI.getW() <<std::endl;
    std::cout <<" Aci_min.back()\n" <<  Aci_min.back() <<std::endl;
    std::cout <<" Aci_min.back().inverse()\n" <<  Aci_min.back().inverse() <<std::endl;
    std::cout <<"Aci.eigenvalues().real()\n" << es.eigenvalues().real() <<std::endl;
    std::cout <<"Aci.eigenvectors().real()\n" << es.eigenvectors().real() <<std::endl;
    std::cout <<"Aci\n" << Aci <<std::endl;
    std::cout <<"Dsi_max\n" << Dsi_max <<std::endl;
    std::cout <<"epsilon_M\n" << epsilon_M <<std::endl;
    std::cout <<"Dsi_error\n" << Dsi_error <<std::endl;
    std::cout <<"Dsi_max.eigenvalues().real()\n" << Dsi_max.eigenvalues().real()<<std::endl;
    std::cout <<"Dsi_error.eigenvalues().real()\n" << Dsi_error.eigenvalues().real() <<std::endl;

    if(Dsi_error.eigenvalues().real().minCoeff() >= 0){
      limit_success = true;
    }

    double lamdaci, lamdaci_min;
    if(!limit_success){
      for (int i = 0; i<SI.BD_max.size(); ++i) {
        if(SI.BD_max[i].rows() != SI.BD_max[i].cols() || SI.BD_max[i].cols() != SI.getNum()){
          continue;
        }
        lamdaci = minGEV(Dsi_error, SI.BD_max[i]);
        lamdaci_min = -minGEV(Dsi, SI.BD_max[i]);
        if(lamdaci > 0){
          lamdaci = 0;
        }else if(lamdaci < lamdaci_min){
          lamdaci = lamdaci_min;
        }
        Dsi = Dsi + lamdaci * SI.BD_max[i];
        Dsi_error = Dsi_max - Dsi - epsilon_M;
        if(Dsi_error.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
      }
    }

    if(!limit_success){
      lamdaci = minGEV(Dsi_error, Dsi);
      lamdaci_min = -1.0;
      if(lamdaci > 0){
        lamdaci = 0;
      }else if(lamdaci < lamdaci_min){
        lamdaci = lamdaci_min;
      }
      Dsi = Dsi + lamdaci * Dsi;
      Dsi_error = Dsi_max - Dsi - epsilon_M;
    }
    double min_ev_Dsi = Dsi.eigenvalues().real().minCoeff();
    if(min_ev_Dsi < 0.0){
      Dsi += -min_ev_Dsi * Eigen::MatrixXd::Identity(SI.getNum(),SI.getNum());
      min_ev_Dsi = Dsi.eigenvalues().real().minCoeff();
    }

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Sci = Aci_min.back() * SI.getW();
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Bi;

    Bi = ((Dsi + epsilon_M * epsilon_M).inverse() - Aci).inverse();

    //    Aci_min.push_back(Aci_min.back() + Sci * Bi * Sci.transpose());
    Aci_min.push_back(Aci_min.back() + Aci_min.back() * SI.getW() * Bi * SI.getW().transpose() * Aci_min.back());

    std::cout <<"Dsi\n" << Dsi <<std::endl;
    std::cout << "Sci   \n" << Sci << std::endl;
    std::cout << "Bi   \n" << Bi << std::endl;
    std::cout << "Aci_min.back()   \n" << Aci_min.back() << std::endl;
    std::cout << "SI.getW().transpose() * Aci_min.back() * SI.getW()   \n" << SI.getW().transpose() * Aci_min.back() * SI.getW() << std::endl;
    return Dsi;
  }

  void limitMaxDc(Hierarchical_Screw3_Impedance& HSI){
    HSI.imp_hat.D.fill(0);
    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else if(HSI.SI_v[i].getNum() == 1){
        HSI.SI_v[i].Ds_Lmaxed.resize(1,1);
        if(DLmined){
          HSI.SI_v[i].Ds_Lmaxed(0,0) = limitMaxDs(HSI.SI_v[i].getW(), HSI.SI_v[i].Ds_Lmined(0,0));
        }else{
          HSI.SI_v[i].Ds_Lmaxed(0,0) = limitMaxDs(HSI.SI_v[i].getW(), HSI.SI_v[i].getDs()(0,0));
        }
        HSI.imp_hat.D = HSI.imp_hat.D + HSI.SI_v[i].getW() * HSI.SI_v[i].Ds_Lmaxed(1,1) * HSI.SI_v[i].getW().transpose();
      }else{
        HSI.SI_v[i].Ds_Lmaxed.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        HSI.SI_v[i].Ds_Lmaxed = limitMaxDs(HSI.SI_v[i]);
        HSI.imp_hat.D = HSI.imp_hat.D + HSI.SI_v[i].getW() * HSI.SI_v[i].Ds_Lmaxed(1,1) * HSI.SI_v[i].getW().transpose();
      }
    }
    DLmaxed = true;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMinHs(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs, Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs_min){
    esDD.compute(Hs_min - Hs);
    Eigen::Matrix<double, Eigen::Dynamic, 1> lamada = esDD.eigenvalues();
    for(int i =0; i<6; ++i){
      if(lamada[i] < 0.0){
        Hs -= esDD.eigenvectors().col(i) * lamada[i] * esDD.eigenvectors().col(i).transpose();
      }
    }
    return Hs;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMinHs(Screw3_Impedance& SI){
    double epsilon = 1e-4;
    bool limit_success = false;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_min;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_inv;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_new;
    Hsi_min = (SI.getW().transpose() * Uc_max * SI.getW()).inverse();
    Hsi_inv = SI.getW().transpose() * Uci.back() * SI.getW();
    Hsi = Hsi_inv.inverse();

    Hsi_new = limitMinHs(Hsi, Hsi_min);

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Yi = Hsi * (Hsi_new.inverse() - Hsi_inv) * Hsi;
    Uci.push_back(Uci.back() + Uci.back() * SI.getW() * Yi * SI.getW().transpose() * Uci.back());
    return Hsi_new;
  }

  Eigen::Matrix<double, 6, 6> limitMinHc(Eigen::Matrix<double, 6, 6> Hc){
    es66.compute(Hc_min - Hc);
    Eigen::Matrix<double, 6, 1> lamada = es66.eigenvalues();
    for(int i =0; i<6; ++i){
      if(lamada[i] < 0.0){
        Hc -= es66.eigenvectors().col(i) * lamada[i] * es66.eigenvectors().col(i).transpose();
      }
    }
    return Hc;
  }

  Eigen::Matrix<double, 6, 6> limitHc(Hierarchical_Screw3_Impedance& HSI){

    Eigen::Matrix<double, 6, 6> Hc_set =  HSI.getHc_set();
    Eigen::Matrix<double, 6, 6> Hc_r6 = limitMinHc(Hc_set);
    Uci.clear();
    Uci.push_back(Hc_set.inverse());
    for (int i = 0; i<HSI.H_num; ++i) {
      if(!HSI.SI_v[i].optH) continue;
      limitMinHs(HSI.SI_v[i]);
    }
    Hcl = limitMinHc(Uci.back().inverse());
    Ucl = Hcl.inverse();
    return Hcl;
  }

  template <class MatT>
  Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> pseudo_inverse(const MatT& mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-8}) // choose appropriately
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
        //        singularValuesInv(i, i) = Scalar{0};
        singularValuesInv(i, i) = Scalar{1} / tolerance;
      }
    }
    return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
  }

};
*/













// limitMaxHs
/*
 *
  Eigen::Matrix<double, 6, 6> limitMaxHc(Eigen::Matrix<double, 6, 6> Hc){
    es66.compute(Hc_max - Hc);
    Eigen::Matrix<double, 6, 1> lamada = es66.eigenvalues();
    for(int i =0; i<6; ++i){
      if(lamada[i] < 0.0){
        Hc += es66.eigenvectors().col(i) * lamada[i] * es66.eigenvectors().col(i).transpose();
      }
    }
    return Hc;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMaxHs(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs, Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs_max){
    esDD.compute(Hs_max - Hs);
    Eigen::Matrix<double, Eigen::Dynamic, 1> lamada = esDD.eigenvalues();
    for(int i =0; i<6; ++i){
      if(lamada[i] < 0.0){
        Hs += esDD.eigenvectors().col(i) * lamada[i] * esDD.eigenvectors().col(i).transpose();
      }
    }
    return Hs;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMaxHs(Screw3_Impedance& SI){
    double epsilon = 1e-4;
    bool limit_success = false;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_max;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_inv;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_new;
    Hsi_max = (SI.getW().transpose() * Uc_min * SI.getW()).inverse();
    Hsi_inv = SI.getW().transpose() * Uci.back() * SI.getW();
    Hsi = Hsi_inv.inverse();

    Hsi_new = limitMaxHs(Hsi, Hsi_max);

    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Yi = Hsi * (Hsi_new.inverse() - Hsi_inv) * Hsi;
    Uci.push_back(Uci.back() + Uci.back() * SI.getW() * Yi * SI.getW().transpose() * Uci.back());
    return Hsi_new;
  }

 *
 */

// limitMaxHs
/*
double limitMaxHs(Screw3 w, double Hsi){
  return limitMaxHs(w.S(),Hsi);
}

double limitMaxHs(Eigen::Matrix<double,6,1> w, double Hsi){
  double epsilon = 1e-4;
  double Hsi_max = 1 / (w.transpose() * Uci_min.back() * w);
  Hsi = std::min(Hsi, Hsi_max-epsilon);
  Hsi = std::max(Hsi, 0.0);
//    Eigen::Matrix<double, 6, 1> ri = Uci_min.back() * w;
  double yi;
  if(Hsi_max - Hsi >= epsilon){
    yi = Hsi * Hsi_max / (Hsi_max - Hsi);
  }else{
    yi = Hsi * Hsi_max / epsilon;
  }
//    std::cout << "Hsi_max  " << Hsi_max <<std::endl;
//    std::cout << "Hsi  " << Hsi <<std::endl;
//    std::cout << "yi  " << yi <<std::endl;
  Uci_min.push_back(Uci_min.back() + Uci_min.back() * w * yi * w.transpose() * Uci_min.back());
  return Hsi;
}

Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMaxHs(Screw3_Impedance& SI){
  double epsilon = 1e-3;
  bool limit_success = false;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_max;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hsi_error;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Uci;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;
  Hsi_error.resize(SI.getNum(),SI.getNum());
  Hsi.resize(SI.getNum(),SI.getNum());
  Hsi = SI.getHs();
  Hsi_max.resize(SI.getNum(),SI.getNum());
  Uci.resize(SI.getNum(),SI.getNum());
  epsilon_M.resize(SI.getNum(),SI.getNum());
  Uci = SI.getW().transpose() * Uci_min.back() * SI.getW();

//    Hsi_max = Uci.inverse();
  Hsi_max = pseudo_inverse(Uci);
  Eigen::EigenSolver<Eigen::Matrix<double,Eigen::Dynamic, Eigen::Dynamic>> es(Uci);
  es.compute(Uci);
  std::cout <<" Uci_min.back()\n" <<  Uci_min.back() <<std::endl;
  std::cout <<" Uci_min.back().inverse()\n" <<  Uci_min.back().inverse() <<std::endl;
  std::cout <<"Uci.eigenvalues().real()\n" << es.eigenvalues().real() <<std::endl;
  std::cout <<"Uci.eigenvectors().real()\n" << es.eigenvectors().real() <<std::endl;


  epsilon_M = Eigen::MatrixXd::Identity(SI.getNum(),SI.getNum());
  epsilon_M = epsilon_M  * epsilon;
  Hsi_error = Hsi_max - Hsi - epsilon_M;
  std::cout <<"Uci\n" << Uci <<std::endl;
  std::cout <<"Hsi_max\n" << Hsi_max <<std::endl;
  std::cout <<"epsilon_M\n" << epsilon_M <<std::endl;
  std::cout <<"Hsi\n" << Hsi <<std::endl;
  std::cout <<"Hsi_error\n" << Hsi_error <<std::endl;
  std::cout <<"Hsi_max.eigenvalues().real()\n" << Hsi_max.eigenvalues().real()<<std::endl;
  std::cout <<"Hsi_error.eigenvalues().real()\n" << Hsi_error.eigenvalues().real() <<std::endl;
  if(Hsi_error.eigenvalues().real().minCoeff() >= 0){
    limit_success = true;
  }

  double lamdaci, lamdaci_min;
  if(!limit_success){
    for (int i = 0; i<SI.BH_max.size(); ++i) {
      if(SI.BH_max[i].rows() != SI.BH_max[i].cols() || SI.BH_max[i].cols() != SI.getNum()){
        continue;
      }
      lamdaci = minGEV(Hsi_error, SI.BH_max[i]);
      lamdaci_min = -minGEV(Hsi, SI.BH_max[i]);
      if(lamdaci > 0){
        lamdaci = 0;
      }else if(lamdaci < lamdaci_min){
        lamdaci = lamdaci_min;
      }
      Hsi = Hsi + lamdaci * SI.BH_max[i];
      Hsi_error = Hsi_max - Hsi - epsilon_M;
      if(Hsi_error.eigenvalues().real().minCoeff() >= 0){
        limit_success = true;
        break;
      }
    }
  }

  std::cout << "00000000000000000000" << std::endl;
  if(!limit_success){
    lamdaci = minGEV(Hsi_error, Hsi);
    std::cout << "11111111111111111" << std::endl;
    std::cout << "lamdaci   " << lamdaci << std::endl;
    lamdaci_min = -1.0;
    if(lamdaci > 0){
      lamdaci = 0;
    }else if(lamdaci < lamdaci_min){
      lamdaci = lamdaci_min;
    }
    std::cout << "2222222222222222222222" << std::endl;
    Hsi = Hsi + lamdaci * Hsi;
    Hsi_error = Hsi_max - Hsi - epsilon_M;
  }
  std::cout << "333333333333333333" << std::endl;
  double min_ev_Hsi = Hsi.eigenvalues().real().minCoeff();
  if(min_ev_Hsi < 0.0){
    Hsi += -min_ev_Hsi * Eigen::MatrixXd::Identity(SI.getNum(),SI.getNum());
    min_ev_Hsi = Hsi.eigenvalues().real().minCoeff();
  }

  std::cout << "444444444444444444" << std::endl;

//    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Rci = Uci_min.back() * SI.getW();
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Yi;

  Yi = ((Hsi + epsilon_M * epsilon_M).inverse() - Uci).inverse();

  Uci_min.push_back(Uci_min.back() + Uci_min.back() * SI.getW() * Yi* SI.getW().transpose() * Uci_min.back());
  std::cout <<"Hsi\n" << Hsi <<std::endl;
  std::cout << "Yi   \n" << Yi << std::endl;
  std::cout << "Uci_min.back()   \n" << Uci_min.back() << std::endl;
  std::cout << "SI.getW().transpose() * Uci_min.back() * SI.getW()   \n" << SI.getW().transpose() * Uci_min.back() * SI.getW() << std::endl;
  return Hsi;
}

  void limitMaxHs(Hierarchical_Screw3_Impedance& HSI){
    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else if(HSI.SI_v[i].getNum() == 1){
        HSI.SI_v[i].Hs_Lmaxed.resize(1,1);
        HSI.SI_v[i].Hs_Lmaxed(0,0) = limitMaxHs(HSI.SI_v[i].getW(), HSI.SI_v[i].getHs()(0,0));
      }else{
        HSI.SI_v[i].Hs_Lmaxed.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        HSI.SI_v[i].Hs_Lmaxed = limitMaxHs(HSI.SI_v[i]);
      }
    }
    HLmaxed = true;
  }


*/


// limitMinHs
/*
  *
 double limitMinHs(Eigen::Matrix<double, 6, 1> w, double Hsi_hat){
   double epsilon = 1e-4;
   double Hsi_min = 1 / (w.transpose() * Uc_max * w);
   double Hsi = 1 / (w.transpose() * Uci.back() * w);

   double Hsi_new = std::max(Hsi, Hsi_min+epsilon);
//    Eigen::Matrix<double, 6, 1> ri = Uci.back() * w;
   double yi = (1/Hsi_new - 1/Hsi) * Hsi * Hsi;
   Uci.push_back(Uci.back() + Uci.back() * w * yi * w.transpose() * Uci.back());
   return Hsi_new;
 }

 Eigen::Matrix<double, 6, 6> limitMinHs(Hierarchical_Screw3_Impedance& HSI){
   Uci.clear();
   Uci.push_back(Hc_r6.inverse());

   for (int i = 0; i<HSI.H_num; ++i) {
     if(HSI.SI_v[i].getNum() == 0){
       continue;
     }else if(HSI.SI_v[i].getNum() == 1){
       HSI.SI_v[i].Hs_Lmined.resize(1,1);
       HSI.SI_v[i].Hs_Lmined(0,0) = limitMinHs(HSI.SI_v[i].getW());
     }else{
       HSI.SI_v[i].Hs_Lmined.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
       HSI.SI_v[i].Hs_Lmined = limitMinHs(HSI.SI_v[i]);
     }
   }
   HLmined = true;
   HSI.setUc_hat(Uci.back());
   HSI.imp_hat.H = Uci.back().inverse();
   return HSI.imp_hat.H;
 }
 */


// limit min Kc Dc
/*
 *   double limitMinKs(Screw3 w){
    return limitMinKs(w.S());
  }

  double limitMinKs(Eigen::Matrix<double, 6, 1> w){
    double epsilon = 1e-2;
    double Ksi_min = 1 / (w.transpose() * Cc_min * w);
    double Ksi = 1 / (w.transpose() * Cci.back() * w);
    double Ksi_new = std::max(Ksi, Ksi_min+epsilon);
//    Eigen::Matrix<double, 6, 1> ti = Cci.back() * w;
    double ai = (1/Ksi_new - 1/Ksi) * Ksi * Ksi;
    Cci.push_back(Cci.back() + Cci.back() * w * ai * w.transpose() * Cci.back());
    return Ksi_new;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMinKs(Screw3_Impedance& SI){
    double epsilon = 1e-2;
    bool limit_success = false;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_min;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_inv;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_new;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ksi_error;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;
    Ksi_min = (SI.getW().transpose() * Cc_min * SI.getW()).inverse();
    Ksi_inv = SI.getW().transpose() * Cci.back() * SI.getW();
    Ksi = Ksi_inv.inverse();
    Ksi_new = Ksi;
    Ksi_error.resize(SI.getNum(),SI.getNum());
    epsilon_M.resize(SI.getNum(),SI.getNum());
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;
    Ksi_error = Ksi_new - Ksi_min - epsilon_M;

    if(Ksi_error.eigenvalues().real().minCoeff() >= 0){
      limit_success = true;
    }

    double lamdaci, lamdaci_min;
    if(!limit_success){
      for (int i = 0; i<SI.BK_min.size(); ++i) {
        if(SI.BK_min[i].rows() != SI.BK_min[i].cols() || SI.BK_min[i].cols() != SI.getNum()){
          continue;
        }
        lamdaci = minGEV(Ksi_error, SI.BK_min[i]);
        if(lamdaci > 0){
          lamdaci = 0;
        }
        Ksi_new = Ksi_new - lamdaci * SI.BK_min[i];
        Ksi_error = Ksi_new - Ksi_min - epsilon_M;
        if(Ksi_error.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
      }
    }

    if(!limit_success){
      lamdaci = minGEV(Ksi_error, Ksi_new);
      lamdaci_min = -1.0;
      if(lamdaci > 0){
        lamdaci = 0;
      }else if(lamdaci < lamdaci_min){
        lamdaci = lamdaci_min;
      }
      Ksi_new = Ksi_new - lamdaci * Ksi_new;
      Ksi_error = Ksi_new - Ksi_min - epsilon_M;
    }
//    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ti = Cci.back() * SI.getW();
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ai = Ksi * (Ksi_new.inverse() - Ksi_inv) * Ksi;
    Cci.push_back(Cci.back() + Cci.back() * SI.getW() * Ai* SI.getW().transpose() * Cci.back());
    return Ksi_new;
  }


  Eigen::Matrix<double, 6, 6>  limitMinKs(Hierarchical_Screw3_Impedance& HSI){
    Kc_r6 = HSI.constructKc_r6(Cc_max.inverse(), false);
    Cci.clear();
    Cci.push_back(Kc_r6.inverse());

    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else if(HSI.SI_v[i].getNum() == 1){
        HSI.SI_v[i].Ks_Lmined.resize(1,1);
        HSI.SI_v[i].Ks_Lmined(0,0) = limitMinKs(HSI.SI_v[i].getW());
      }else{
        HSI.SI_v[i].Ks_Lmined.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        HSI.SI_v[i].Ks_Lmined = limitMinKs(HSI.SI_v[i]);
      }
    }
    KLmined = true;
    return Cci.back().inverse();
  }

  double limitMinDs(Screw3 w){
    return limitMinDs(w.S());
  }

  double limitMinDs(Eigen::Matrix<double, 6, 1> w){
    double epsilon = 1e-3;
    double Dsi_min = 1 / (w.transpose() * Ac_min * w);
    double Dsi = 1 / (w.transpose() * Aci.back() * w);
    double Dsi_new = std::max(Dsi, Dsi_min+epsilon);
//    Eigen::Matrix<double, 6, 1> si = Aci.back() * w;
    double bi = (1/Dsi_new - 1/Dsi) * Dsi * Dsi;
    Aci.push_back(Aci.back() + Aci.back() * w * bi * w.transpose() * Aci.back());
    return Dsi_new;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> limitMinDs(Screw3_Impedance& SI){
    double epsilon = 1e-3;
    bool limit_success = false;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_min;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_inv;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_new;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Dsi_error;
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> epsilon_M;
    Dsi_min = (SI.getW().transpose() * Ac_min * SI.getW()).inverse();
    Dsi_inv = SI.getW().transpose() * Aci.back() * SI.getW();
    Dsi = Dsi_inv.inverse();
    Dsi_new = Dsi;

    Dsi_error.resize(SI.getNum(),SI.getNum());
    epsilon_M.resize(SI.getNum(),SI.getNum());
    epsilon_M.setIdentity();
    epsilon_M = epsilon_M  * epsilon;

    Dsi_error = Dsi_new - Dsi_min - epsilon_M;
    if(Dsi_error.eigenvalues().real().minCoeff() >= 0){
      limit_success = true;
    }
    double lamdaci, lamdaci_min;
    if(!limit_success){
      for (int i = 0; i<SI.BD_min.size(); ++i) {
        if(SI.BD_min[i].rows() != SI.BD_min[i].cols() || SI.BD_min[i].cols() != SI.getNum()){
          continue;
        }
        if(Dsi_error.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
        lamdaci = minGEV(Dsi_error, SI.BD_min[i]);
        if(lamdaci > 0){
          lamdaci = 0;
        }
        Dsi_new = Dsi_new - lamdaci * SI.BD_min[i];
        Dsi_error = Dsi_new - Dsi_min - epsilon_M;
        if(Dsi_error.eigenvalues().real().minCoeff() >= 0){
          limit_success = true;
          break;
        }
      }
    }
    if(!limit_success){
      lamdaci = minGEV(Dsi_error, Dsi_new);
      lamdaci_min = -1.0;
      if(lamdaci > 0){
        lamdaci = 0;
      }else if(lamdaci < lamdaci_min){
        lamdaci = lamdaci_min;
      }
      Dsi_new = Dsi_new - lamdaci * Dsi_new;
      Dsi_error = Dsi_new - Dsi_min - epsilon_M;
    }
//    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Si = Aci.back() * SI.getW();
    Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Bi = Dsi * (Dsi_new.inverse() - Dsi_inv) * Dsi;
    Aci.push_back(Aci.back() + Aci.back() * SI.getW() * Bi* SI.getW().transpose() * Aci.back());

    return Dsi_new;
  }

  Eigen::Matrix<double, 6, 6>  limitMinDs(Hierarchical_Screw3_Impedance& HSI){

    Dc_r6 = HSI.constructDc_r6(Ac_max.inverse(), false);
    Aci.clear();
    Aci.push_back(Dc_r6.inverse());

    for (int i = 0; i<HSI.H_num; ++i) {
      if(HSI.SI_v[i].getNum() == 0){
        continue;
      }else if(HSI.SI_v[i].getNum() == 1){
        HSI.SI_v[i].Ds_Lmined.resize(1,1);
        HSI.SI_v[i].Ds_Lmined(0,0) = limitMinDs(HSI.SI_v[i].getW());
      }else{
        HSI.SI_v[i].Ds_Lmined.resize(HSI.SI_v[i].getNum(),HSI.SI_v[i].getNum());
        HSI.SI_v[i].Ds_Lmined = limitMinDs(HSI.SI_v[i]);
      }
    }
    DLmined = true;
    return Aci.back().inverse();
  }

  double limitMinHs(Screw3 w){
    return limitMinHs(w.S());
  }
*/

#endif // SCREW_IMP_LIMIT_H
