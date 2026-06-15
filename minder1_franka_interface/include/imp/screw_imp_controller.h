#ifndef SCREW_IMP_CONTROLLER_H
#define SCREW_IMP_CONTROLLER_H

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
#include "robot_kit/robot_state.h"
#include "imp/screw.h"
#include "imp/imp_controller.h"

struct Impedance6_Parameters{
  Eigen::Matrix<double, 6, 6> K;
  Eigen::Matrix<double, 6, 6> D;
  Eigen::Matrix<double, 6, 6> H;
  Eigen::Matrix<double, 6, 1> Fi;

  inline void setHDK(Eigen::Matrix<double, 6, 6> _H, Eigen::Matrix<double, 6, 6> _D, Eigen::Matrix<double, 6, 6> _K){
    K = _K;
    D = _D;
    H = _H;
  }

  inline void setK(Eigen::Matrix<double, 6, 6> _K){
    K = _K;
  }

  inline void setD(Eigen::Matrix<double, 6, 6> _D){
    D = _D;
  }

  inline void setH(Eigen::Matrix<double, 6, 6> _H){
    H = _H;
  }
};

enum Parameters_Limit{
  eigenvalue_direction,
  conservative_direction,
  specificed_eigenvalue_direction,
  specificed_conservative_direction,
};

struct Screw3_Impedance{
  //  Impedance<6> imp_c;
private:
  std::vector<Screw3> W_v;  //_v: vector
  std::vector<double> Ks_v;
  std::vector<double> Ds_v;
  std::vector<double> Hs_v;



  Eigen::Matrix<double, 6, Eigen::Dynamic> W_m;  //_m: matrix
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ks_m;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ds_m;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs_m;

  //  Eigen::Matrix<double, Eigen::Dynamic, 1> Fsd;
  Eigen::Matrix<double, 6, 1> Fcd;

  size_t num;
public:
  std::vector<double> Fsd_v;
  std::vector<double> Fsn_v;
  std::vector<double> Fsp_v;

  Eigen::Matrix<double, 6, 6> Kc_m;
  Eigen::Matrix<double, 6, 6> Dc_m;
  Eigen::Matrix<double, 6, 6> Hc_m;

  //  Eigen::Matrix<double, 6, 6> Hc_r6;

  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> BK_max;
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> BD_max;
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> BH_max;

  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> BK_min;
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> BD_min;
  std::vector<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic>> BH_min;

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ks_Lmaxed; // limited num
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ds_Lmaxed;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs_Lmaxed;

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ks_Lmined;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Ds_Lmined;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> Hs_Lmined;

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> W_MLIG;

  Parameters_Limit KLimitMethod;
  Parameters_Limit DLimitMethod;
  Parameters_Limit HLimitMethod;

  bool newDataflag;
  bool newMLIGflag;

  Screw3_Impedance(){
    newDataflag = false;
    newMLIGflag = false;
    Kc_m.fill(0);
    Dc_m.fill(0);
    Hc_m.fill(0);
    Fcd.fill(0);
    num = 0;

    KLimitMethod = Parameters_Limit::conservative_direction;
    DLimitMethod = Parameters_Limit::conservative_direction;
    HLimitMethod = Parameters_Limit::conservative_direction;
  }


  /*
   * if Hsi > 0
   * if Hsi < 0
   */
  size_t addImpPoint(Screw3 wi, double Hsi, double Dsi, double Ksi, double Fsni=-100, double Fspi=100, double Fsdi=0){
    W_v.push_back(wi);
    Hs_v.push_back(Hsi);
    Ds_v.push_back(Dsi);
    Ks_v.push_back(Ksi);
    Fsn_v.push_back(Fsni);
    Fsp_v.push_back(Fspi);
    Fsd_v.push_back(Fsdi);
    Fcd += wi.S() * Fsdi;
    num = W_v.size();
    newDataflag = true;
    newMLIGflag = true;
    updateMatrix();
    return num-1;
  }

  inline size_t getNum(){
    return num;
  }

  bool resetPointi(size_t i, Screw3 wi){
    if(num <= i){
      return false;
    }
    Fcd.fill(0);
    for (int i=0; i<num;++i) {
      Fcd += W_v[i].S() * Fsd_v[i];
    }
    W_v[i] = wi;
    W_m.col(i) = W_v[i].S();
    newDataflag = true;
    newMLIGflag = true;
    updateMatrix();
    return true;
  }

  bool resetImpPointi(size_t i, Screw3 wi, double Hsi, double Dsi, double Ksi, double Fsni=-100, double Fspi=100, double Fsdi=0){
    if(num <= i){
      return false;
    }
    W_v[i] = wi;
    Hs_v[i] = Hsi;
    Ds_v[i] = Dsi;
    Ks_v[i] = Ksi;
    Fsn_v[i] = Fsni;
    Fsp_v[i] = Fspi;
    Fsd_v[i] = Fsdi;
    Fcd.fill(0);
    for (int i=0; i<num;++i) {
      Fcd += W_v[i].S() * Fsd_v[i];
    }
    W_m.col(i) = W_v[i].S();
    Ks_m(i,i) = Ksi;
    Ds_m(i,i) = Dsi;
    Hs_m(i,i) = Hsi;
    newDataflag = true;
    newMLIGflag = true;
    updateMatrix();
    return true;
  }

  bool resetImpi(size_t i, double Hsi, double Dsi, double Ksi, double Fsni=-100, double Fspi=100, double Fsdi=0){
    if(num <= i){
      return false;
    }

    Hs_v[i] = Hsi;
    Ds_v[i] = Dsi;
    Ks_v[i] = Ksi;
    Fsn_v[i] = Fsni;
    Fsp_v[i] = Fspi;
    Fsd_v[i] = Fsdi;
    Fcd.fill(0);
    for (int i=0; i<num;++i) {
      Fcd += W_v[i].S() * Fsd_v[i];
    }
    Ks_m(i,i) = Ksi;
    Ds_m(i,i) = Dsi;
    Hs_m(i,i) = Hsi;
    newDataflag = true;
    updateMatrix();
    return true;
  }

  size_t popBackImpPointi(){
    if(num < 1){
      return num;
    }
    Fcd -= W_v.back().S() * Fsd_v.back();
    W_v.pop_back();
    Hs_v.pop_back();
    Ds_v.pop_back();
    Ks_v.pop_back();
    Fsn_v.pop_back();
    Fsp_v.pop_back();
    Fsd_v.pop_back();
    num = W_v.size();
    newDataflag = true;
    newMLIGflag = true;
    updateMatrix();
    return num-1;
  }

  void updateMatrix(){
    if(newDataflag && num > 0){
      W_m.resize(6, num);
      Ks_m.resize(num, num);
      Ds_m.resize(num, num);
      Hs_m.resize(num, num);
      W_m.fill(0);
      Ks_m.fill(0);
      Ds_m.fill(0);
      Hs_m.fill(0);
      for(int i = 0; i < num; ++i){
        W_m.col(i) = W_v[i].S();
        Ks_m(i,i) = Ks_v[i];
        Ds_m(i,i) = Ds_v[i];
        Hs_m(i,i) = Hs_v[i];
      }
      newDataflag = false;
    }else if(num == 0){
      Ks_m.fill(0);
      Ds_m.fill(0);
      Hs_m.fill(0);
    }
  }

  bool addBK_both(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BK_both){
    if(BK_both.cols() == BK_both.rows() &&  BK_both.rows() == num){
      if(BK_max.size() != 0 && BK_both.cols() != BK_max[0].cols()){
        BK_max.clear();
        std::cout << "!!! dim cols != dim BK_max[0] !!!\n  BK_both.cols()  " << BK_both.cols() << "  BK_max.cols()  " << BK_max[0].cols() << std::endl;
      }
      BK_max.push_back(BK_both);
      if(BK_min.size() != 0 && BK_both.cols() != BK_min[0].cols()){
        BK_min.clear();
        std::cout << "!!! dim cols != dim BK_min[0] !!!\n  BK_both.cols()  " << BK_both.cols() << "  BK_min.cols()  " << BK_min[0].cols() << std::endl;
      }
      BK_min.push_back(BK_both);
    }else{
      std::cout << "!!! dim BK_both.cols() != dim BK_both.rows() != num !!!\n  BK_both.cols()  " << BK_both.rows() << "  BK_both.rows()  " << BK_both.rows() << "  num  " << num << std::endl;
      return false;
    }
    return true;
  }

  bool addBD_both(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BD_both){
    if(BD_both.cols() == BD_both.rows() &&  BD_both.rows() == num){
      if(BD_max.size() != 0 && BD_both.cols() != BD_max[0].cols()){
        BD_max.clear();
        std::cout << "!!! dim cols != dim BD_max[0] !!!\n  BD_both.cols()  " << BD_both.cols() << "  BD_max.cols()  " << BD_max[0].cols() << std::endl;
      }
      BD_max.push_back(BD_both);
      if(BD_min.size() != 0 && BD_both.cols() != BD_min[0].cols()){
        BD_min.clear();
        std::cout << "!!! dim cols != dim BD_min[0] !!!\n  BD_both.cols()  " << BD_both.cols() << "  BD_min.cols()  " << BD_min[0].cols() << std::endl;
      }
      BD_min.push_back(BD_both);
    }else{
      std::cout << "!!! dim BD_both.cols() != dim BD_both.rows() != num !!!\n  BD_both.cols()  " << BD_both.rows() << "  BD_both.rows()  " << BD_both.rows() << "  num  " << num << std::endl;
      return false;
    }
    return true;
  }

  bool addBH_both(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BH_both){
    if(BH_both.cols() == BH_both.rows() &&  BH_both.rows() == num){
      if(BH_max.size() != 0 && BH_both.cols() != BH_max[0].cols()){
        BH_max.clear();
        std::cout << "!!! dim cols != dim BH_max[0] !!!\n  H_both.cols()  " << BH_both.cols() << "  BH_max.cols()  " << BH_max[0].cols() << std::endl;
      }
      BH_max.push_back(BH_both);
      if(BH_min.size() != 0 && BH_both.cols() != BH_min[0].cols()){
        BH_min.clear();
        std::cout << "!!! dim cols != dim BH_min[0] !!!\n  BH_both.cols()  " << BH_both.cols() << "  BH_min.cols()  " << BH_min[0].cols() << std::endl;
      }
      BH_min.push_back(BH_both);
    }else{
      std::cout << "!!! dim BH_both.cols() != dim BH_both.rows() != num !!!\n  BH_both.cols()  " << BH_both.rows() << "  BH_both.rows()  " << BH_both.rows() << "  num  " << num << std::endl;
      return false;
    }
    return true;
  }

  bool addBK_max(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BK_max_){
    if(BK_max_.cols() == BK_max_.rows() &&  BK_max_.rows() == num){
      if(BK_max.size() != 0 && BK_max_.cols() != BK_max[0].cols()){
        BK_max.clear();
        std::cout << "!!! dim BK_max_ cols != dim BK_max[0] !!!\n  BK_max.cols()  " << BK_max_.cols() << "  BK_max.cols()  " << BK_max[0].cols() << std::endl;
      }
      BK_max.push_back(BK_max_);
    }else{
      std::cout << "!!! dim BK_max_.cols() != dim BK_max_.rows() != num !!!\n  BK_max.cols()  " << BK_max_.rows() << "  BK_max.rows()  " << BK_max_.rows() << "  num  " << num << std::endl;
      return false;
    }
    return true;
  }

  bool addBD_max(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BD_max_){
    if(BD_max_.cols() == BD_max_.rows() &&  BD_max_.rows() == num){
      if(BD_max.size() != 0 && BD_max[0].cols() != BD_max[0].cols()){
        BD_max.clear();
        std::cout << "!!! dim BD_max != dim BD_max !!!\n  BD_max.cols()  " << BD_max[1].cols() << "  BD_max_.cols()  " << BD_max_.cols() << std::endl;
      }
      BD_max.push_back(BD_max_);
      return true;
    }else{
      std::cout << "!!! dim BD_max_.cols() != dim BD_max_.rows() != num !!!\n  BD_max_.cols()  " << BD_max_.rows() << "  BD_max_.rows()  " << BD_max_.rows() << "  num  " << num << std::endl;
      return false;
    }
  }

  bool addBH_max(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BH_max_){
    if(BH_max_.cols() == BH_max_.rows() &&  BH_max_.rows() == num){
      if(BH_max.size() != 0 && BH_max[0].cols() != BH_max[0].cols()){
        BH_max.clear();
        std::cout << "!!! dim BH_max != dim BH_max_ !!!\n  BH_max.cols()  " << BH_max[1].cols() << "  BH_max_.cols()  " << BH_max_.cols() << std::endl;
      }
      BH_max.push_back(BH_max_);
      return true;
    }else{
      std::cout << "!!! dim BH_max_.cols() != dim BH_max_.rows() != num !!!\n  BH_max_.cols()  " << BH_max_.rows() << "  BH_max_.rows()  " << BH_max_.rows() << "  num  " << num << std::endl;
      return false;
    }
  }

  bool addBK_min(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BK_min_){
    if(BK_min_.cols() == BK_min_.rows() &&  BK_min_.rows() == num){
      if(BK_min.size() != 0 && BK_min_.cols() != BK_min[0].cols()){
        BK_min.clear();
        std::cout << "!!! dim BK_min_ cols != dim BK_min[0] !!!\n  BK_min.cols()  " << BK_min_.cols() << "  BK_min.cols()  " << BK_min[0].cols() << std::endl;
      }
      BK_min.push_back(BK_min_);
    }else{
      std::cout << "!!! dim BK_min_.cols() != dim BK_min_.rows() != num !!!\n  BK_min.cols()  " << BK_min_.rows() << "  BK_min.rows()  " << BK_min_.rows() << "  num  " << num << std::endl;
      return false;
    }
    return true;
  }

  bool addBD_min(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BD_min_){
    if(BD_min_.cols() == BD_min_.rows() &&  BD_min_.rows() == num){
      if(BD_min.size() != 0 && BD_min[0].cols() != BD_min[0].cols()){
        BD_min.clear();
        std::cout << "!!! dim BD_min != dim BD_min !!!\n  BD_min.cols()  " << BD_min[1].cols() << "  BD_min_.cols()  " << BD_min_.cols() << std::endl;
      }
      BD_min.push_back(BD_min_);
      return true;
    }else{
      std::cout << "!!! dim BD_min_.cols() != dim BD_min_.rows() != num !!!\n  BD_min_.cols()  " << BD_min_.rows() << "  BD_min_.rows()  " << BD_min_.rows() << "  num  " << num << std::endl;
      return false;
    }
  }

  bool addBH_min(Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> BH_min_){
    if(BH_min_.cols() == BH_min_.rows() &&  BH_min_.rows() == num){
      if(BH_min.size() != 0 && BH_min[0].cols() != BH_min[0].cols()){
        BH_min.clear();
        std::cout << "!!! dim BH_min != dim BH_min_ !!!\n  BH_min.cols()  " << BH_min[1].cols() << "  BH_min_.cols()  " << BH_min_.cols() << std::endl;
      }
      BH_min.push_back(BH_min_);
      return true;
    }else{
      std::cout << "!!! dim BH_min_.cols() != dim BH_min_.rows() != num !!!\n  BH_min_.cols()  " << BH_min_.rows() << "  BH_min_.rows()  " << BH_min_.rows() << "  num  " << num << std::endl;
      return false;
    }
  }

//  Screw3 getWi(size_t i){
//    return W_v[i];
//  }

  double limitFs(size_t i, double Fs){
    if(Fsp_v[i] < 0) Fsp_v[i] = 0;
    if(Fsn_v[i] > 0) Fsn_v[i] = 0;
    if(Fs > Fsp_v[i]) Fs = Fsp_v[i];
    if(Fs < Fsn_v[i]) Fs = Fsn_v[i];
    return Fs;
  }

  double getFspi(size_t i){
    updateMatrix();
    if(Fsp_v[i] < 0) Fsp_v[i] = 0;
    return Fsp_v[i];
  }

  double getFsni(size_t i){
    updateMatrix();
    if(Fsn_v[i] > 0) Fsn_v[i] = 0;
    return Fsn_v[i];
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> getKs(){
    updateMatrix();
    return Ks_m;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> getDs(){
    updateMatrix();
    return Ds_m;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> getHs(){
    updateMatrix();
    return Hs_m;
  }

  double getKsi(int i){
    updateMatrix();
    return Ks_m(i,i);
  }

  double getDsi(int i){
    updateMatrix();
    return Ds_m(i,i);
  }

  double getHsi(int i){
    updateMatrix();
    return Hs_m(i,i);
  }

  Eigen::Matrix<double, Eigen::Dynamic, 1> getKs_v(){
    updateMatrix();
    return Eigen::VectorXd::Map(Ks_v.data(), static_cast<long>(Ks_v.size()));
  }

  Eigen::Matrix<double, Eigen::Dynamic, 1> getDs_v(){
    updateMatrix();
    return Eigen::VectorXd::Map(Ds_v.data(), static_cast<long>(Ds_v.size()));
  }

  Eigen::Matrix<double, Eigen::Dynamic, 1> getHs_v(){
    updateMatrix();
    return Eigen::VectorXd::Map(Hs_v.data(), static_cast<long>(Hs_v.size()));;
  }

  Eigen::Matrix<double, Eigen::Dynamic, 1> getFcd(){
    updateMatrix();
    return Fcd;
  }

  Eigen::Matrix<double, 6, 6> getKc(){
    updateMatrix();
    Kc_m = W_m * Ks_m * W_m.transpose();
    return Kc_m;
  }

  Eigen::Matrix<double, 6, 6> getDc(){
    updateMatrix();
    Dc_m = W_m * Ds_m * W_m.transpose();
    return Dc_m;
  }

  Eigen::Matrix<double, 6, 6> getHc(){
    updateMatrix();
    Hc_m = W_m * Hs_m * W_m.transpose();
    return Hc_m;
  }

  Eigen::Matrix<double, 6, Eigen::Dynamic> getW(){
    updateMatrix();
    return W_m;
  }

  Eigen::Matrix<double, 6, 1> getWi(int i){
    updateMatrix();
    return W_m.col(i);
  }

  bool linearCorrelationJudgment(){
    updateMatrix();
    double det = (W_m.transpose() * W_m).determinant();
    if(std::abs(det) < 1e-5){
      return true;
    }else{
      return false;
    }
  }

  // Maximal nonlinear independent group
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> MLIG(){
    if(!newMLIGflag){
      return W_MLIG;
    }
    updateMatrix();
    newMLIGflag = false;
    Eigen::Matrix<double, 6, Eigen::Dynamic> W_GS = W_m; // Upper triangular matrix of stepped form
    int colNumFix = W_GS.cols();
    for (int i=0; i < colNumFix; ++i){
      for (int j=0; j < 6; ++j){
        if(std::abs(W_GS(j,i)) > 1e-10){
          for(int k = 0; k < colNumFix; ++k){
            if(W_GS(j,k) !=0 && k!=i){
              W_GS.col(k) -= W_GS.col(i) * W_GS(j,k) / W_GS(j,i);
            }
          }
          break;
        }
      }
    }
    int rank=0;
    for (int i=0; i < colNumFix; ++i){
      if(W_GS.col(i).cwiseAbs().sum() > 1e-10){
        W_GS.col(rank) = W_m.col(i);
        ++rank;
      }
    }
    W_MLIG.resize(6,rank);
    W_MLIG = W_GS.topLeftCorner(6,rank);
    return W_MLIG;
  }

};

class Hierarchical_Screw3_Impedance{
//  Eigen::Matrix<double, 6, 6> Hc_set;
//  Eigen::Matrix<double, 6, 6> Hc_platform;

public:
  std::vector<Screw3_Impedance> SI_v;
  size_t H_num;

  bool newHierarchyFlag;

  Impedance6_Parameters imp_screw;
  Impedance6_Parameters imp_hat;

  Eigen::Matrix<double, 6, 1> Fcd;
  Eigen::Matrix<double, 6, 6> Hc_init;
  Eigen::Matrix<double, 6, 6> Dc_init;
  Eigen::Matrix<double, 6, 6> Kc_init;

  Eigen::Matrix<double, 6, Eigen::Dynamic> W_m;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> W_MLIG;
  bool newMLIGflag;

  Hierarchical_Screw3_Impedance(){
    H_num = 0;
    imp_hat.H = Eigen::Matrix<double, 6, 6>::Identity() * 10000;
    Hc_init = Eigen::Matrix<double, 6, 6>::Identity() * 10000;
    newHierarchyFlag = false;
  }

  size_t addhierarchy(Screw3_Impedance SI){
    SI_v.push_back(SI);
    H_num =  SI_v.size();
    newHierarchyFlag = true;
    return H_num-1;
  }

  size_t addhierarchy(){
    SI_v.push_back(Screw3_Impedance());
    H_num =  SI_v.size();
    newHierarchyFlag = true;
    return H_num-1;
  }

  Eigen::Matrix<double, 6, 6> getKc(bool KLmined = false){
    imp_screw.K.fill(0);
    for (int i=0 ; i < H_num; ++i) {
      imp_screw.K += SI_v[i].getKc();
    }
    return imp_screw.K;
  }

  Eigen::Matrix<double, 6, 6> getDc(bool DLmined = false){
    imp_screw.D.fill(0);
    for (int i=0 ; i < H_num; ++i) {
      imp_screw.D += SI_v[i].getDc();
    }
    return imp_screw.D;
  }

  Eigen::Matrix<double, 6, 1> getFcd(){
    Fcd.fill(0);
    bool newFdcFlag = false;
    for (int i=0 ; i < H_num; ++i) {
      Fcd += SI_v[i].getFcd();
    }
    return Fcd;
  }

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> getW(){
    long Wnum = 0;
    for (int i=0 ; i < H_num; ++i) {
      Wnum += SI_v[i].getNum();
    }
    W_m.resize(6, Wnum);
    W_m.fill(0);
    Wnum = 0;
    for(int i=0 ; i < H_num; ++i) {
      W_m.block(0, Wnum, 6, SI_v[i].getNum()) = SI_v[i].getW();
      Wnum += SI_v[i].getNum();
    }
    return W_m;
  }

  Eigen::Matrix<double, 6, 6> getHc_screw(bool HLmaxed = false){
    imp_screw.H.fill(0);
    for (int i=0 ; i < H_num; ++i) {
      imp_screw.H += SI_v[i].getHc();
    }
    return imp_screw.H;
  }

  void setHc_init(Eigen::Matrix<double, 6, 6> Hc_init_)
  {
    Hc_init = Hc_init_;
  }

  void setDc_init(Eigen::Matrix<double, 6, 6> Dc_init_)
  {
    Dc_init = Dc_init_;
  }

  void setKc_init(Eigen::Matrix<double, 6, 6> Kc_init_)
  {
    Kc_init = Kc_init_;
  }

//  Eigen::Matrix<double, 6, 6> getHc_platform(){
//    return Hc_platform;
//  }

//  Eigen::Matrix<double, 6, 6> getHc_set(){
//    getHc_screw();
//    Hc_set = imp_screw.H + Hc_platform;
//    return Hc_set;
//  }

  // Maximal nonlinear independent group
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic> MLIG(){
    bool newMLIGflag = false;
    for (int i=0; i < H_num; ++i){
      newMLIGflag |= SI_v[i].newMLIGflag;
    }
    if(!newMLIGflag){
      return W_MLIG;
    }
    getW();
    Eigen::Matrix<double, 6, Eigen::Dynamic> W_GS = W_m; // Upper triangular matrix of stepped form
    int colNumFix = W_GS.cols();
    for (int i=0; i < colNumFix; ++i){
      for (int j=0; j < 6; ++j){
        if(std::abs(W_GS(j,i)) > 1e-10){
          for(int k = 0; k < colNumFix; ++k){
            if(W_GS(j,k) !=0 && k!=i){
              W_GS.col(k) -= W_GS.col(i) * W_GS(j,k) / W_GS(j,i);
              //              std::cout << "i  " << i << "  j  " << j << "  k  " << k << std::endl;
              //              std::cout << "W_GS\n" << W_GS <<std::endl;
            }
          }
          break;
        }
      }

    }
    //    std::cout << "W_m\n" << W_m <<std::endl;
    //    std::cout << "W_GS\n" << W_GS <<std::endl;

    int rank=0;
    for (int i=0; i < colNumFix; ++i){
      if(W_GS.col(i).cwiseAbs().sum() > 1e-10){
        W_GS.col(rank) = W_m.col(i);
        ++rank;
      }
    }
    //    std::cout << "W_GS rank\n" << W_GS <<std::endl;
    W_MLIG.resize(6,rank);
    W_MLIG = W_GS.topLeftCorner(6,rank);
    //    std::cout << "W_MLIG\n" << W_MLIG <<std::endl;
    return W_MLIG;
  }

/*
  template <class state>
  Eigen::Matrix<double, 6, 1> Fc_imp(state* desiredState, state* actualState, Impedance6_Parameters imp_, Eigen::Matrix<double,6,6> Mc, Eigen::Matrix<double,6,6> Uc_r6){
    Eigen::Matrix<double,6,6> Mc_multi_Uc_r6 = Mc * Uc_r6;
    std::cout << "Mc_multi_Uc_r6\n " << Mc_multi_Uc_r6 <<std::endl;
    std::cout << "getFcd()\n " << getFcd() <<std::endl;
    return (Mc_multi_Uc_r6 - Eigen::Matrix<double,6,6>::Identity()) * actualState->force
        - Mc_multi_Uc_r6 * (imp_.K * (actualState->position - desiredState->position)
                           + imp_.D * (actualState->vel - desiredState->vel))
        - getFcd();
  }
*/

  Eigen::Matrix<double, 6, 1> Fc_screw_imp(Eigen::Matrix<double,6,1> deltaX, Eigen::Matrix<double,6,1> deltadX, Eigen::Matrix<double,6,1> Fe, Impedance6_Parameters imp_, Eigen::Matrix<double,6,6> Mc){
    Eigen::Matrix<double,6,6> Mc_multiply_U6 = Mc * imp_.H.inverse();
//    std::cout << "Mc_multiply_U6\n " << Mc_multiply_U6 <<std::endl;
    return Mc_multiply_U6 * imp_.Fi - Fe - getFcd()
        - Mc_multiply_U6 * (imp_.K * deltaX + imp_.D * deltadX);
  }

  Eigen::Matrix<double, 6, 1> Fc_screw_imp_useFKc(Eigen::Matrix<double,6,1> FKc, Eigen::Matrix<double,6,1> deltadX, Eigen::Matrix<double,6,1> Fe, Impedance6_Parameters imp_, Eigen::Matrix<double,6,6> Mc){ // F_K = W * Ks * delta_Xs
    Eigen::Matrix<double,6,6> Mc_multiply_U6 = Mc * imp_.H.inverse();
//    std::cout << "Mc_multiply_U6\n " << Mc_multiply_U6 <<std::endl;
    return Mc_multiply_U6 * imp_.Fi - Fe - getFcd()
        - Mc_multiply_U6 * (FKc + imp_.D * deltadX);
  }

  template <class state>
  Eigen::Matrix<double, 6, 1> Fc_KD(state* desiredState, state* actualState, Impedance6_Parameters imp_){
    return - imp_.K * (actualState->position - desiredState->position)
        - imp_.D * (actualState->vel - desiredState->vel);
  }

  template <class MatT>
  Eigen::Matrix<typename MatT::Scalar, MatT::ColsAtCompileTime, MatT::RowsAtCompileTime> pseudo_inverse(const MatT& mat, typename MatT::Scalar tolerance = typename MatT::Scalar{1e-5}) // choose appropriately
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
        //        singularValuesInv(i, i) = Scalar{1} / tolerance;
      }
    }
    return svd.matrixV() * singularValuesInv * svd.matrixU().adjoint();
  }

};


#endif //SCREW_IMP_CONTROLLER_H
