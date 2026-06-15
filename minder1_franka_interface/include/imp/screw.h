#ifndef SCREW_H
#define SCREW_H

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


struct Screw3{
private:
  Eigen::Matrix<double,3,1> _s;
  Eigen::Matrix<double,3,1> _r;
  Eigen::Matrix<double,3,1> _s0;
  Eigen::Matrix<double, 6, 1> _S;
  double _h;
public:
  Screw3(){
    _s.fill(0);
    _r.fill(0);
    _s0.fill(0);
    _S.fill((0));
    _h = 0;
  }

  Screw3(Eigen::Matrix<double,3,1> s_, Eigen::Matrix<double,3,1> r_, double h_ = 0){
    _s = s_.normalized();
    _r = r_;
    _h = h_;
    _s0 = _r.cross(_s) + _h * _s;
    _S.head(3) = _s;
    _S.tail(3) = _s0;
  }

  inline void setScrew(Eigen::Matrix<double,3,1> s_, Eigen::Matrix<double,3,1> r_, double h_ = 0){
    if(s_.squaredNorm() <1e-4){
      _s = Eigen::Matrix<double,3,1>::Zero();
      _r = r_;
      _h = 0;
      _s0 = _r;
    }else {
      _s = s_.normalized();
      _r = r_;
      _h = h_;
      _s0 = _r.cross(_s) + _h * _s;
    }
    _S.head(3) = _s;
    _S.tail(3) = _s0;
  }

  inline void setScrew(double sx, double sy, double sz, double rx, double ry, double rz, double h_ = 0){
    _s << sx, sy, sz;
    if(_s.squaredNorm() <1e-4){
      _s = Eigen::Matrix<double,3,1>::Zero();
      _r << rx, ry, rz;
      _h = 0;
      _s0 = _r;
    }else{
      _s.normalize();
      _r << rx, ry, rz;
      _h = h_;
      _s0 = _r.cross(_s) + _h * _s;
    }
    _S.head(3) = _s;
    _S.tail(3) = _s0;
  }

  inline void setS(Eigen::Matrix<double,3,1> s_){
    _s = s_.normalized();
    _s0 = _r.cross(_s) + _h * _s;
    _S.head(3) = _s;
    _S.tail(3) = _s0;
  }

  inline void setS(std::vector<double> s_){
    _s << s_[0], s_[1], s_[2];
    _s0 = _r.cross(_s) + _h * _s;
    _S.head(3) = _s;
    _S.tail(3) = _s0;
  }

  inline void setS(double sx, double sy, double sz){
    _s << sx, sy, sz;
    _s.normalize();
    _s0 = _r.cross(_s) + _h * _s;
    _S.head(3) = _s;
    _S.tail(3) = _s0;
  }

  inline void setR(Eigen::Matrix<double,3,1> r_){
    _r = r_;
    _s0 = _r.cross(_s) + _h * _s;
    _S.tail(3) = _s0;
  }

  inline void setR(double rx, double ry, double rz){
    _r << rx, ry, rz;
    _s0 = _r.cross(_s) + _h * _s;
    _S.tail(3) = _s0;
  }

  inline void setH(double h_){
    _h = h_;
    _s0 = _r.cross(_s) + _h * _s;
    _S.tail(3) = _s0;
  }

  inline const Eigen::Matrix<double, 3, 1>& s() const{
    return _s;
  }

  inline Eigen::Matrix<double, 3, 1> s(){
    return _s;
  }

  inline const Eigen::Matrix<double, 3, 1>& r() const{
    return _r;
  }

  inline Eigen::Matrix<double, 3, 1> r(){
    return _r;
  }

  inline const Eigen::Matrix<double, 3, 1>& s0() const{
    return _s0;
  }

  inline Eigen::Matrix<double, 3, 1> s0(){
    return _s0;
  }

  inline double h(){
    return _h;
  }

  inline const Eigen::Matrix<double, 6, 1>& S() const{
    return _S;
  }

  inline Eigen::Matrix<double, 6, 1> S(){

    return _S;
  }

};





#endif //SCREW_H
