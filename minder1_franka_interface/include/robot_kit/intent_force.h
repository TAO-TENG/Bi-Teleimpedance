#ifndef INTENT_FORCE_H
#define INTENT_FORCE_H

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
#include <robot_kit/robot_dynamics.h>
#include <robot_kit/robot_state.h>
#include <robot_kit/robot_tool.h>



template<size_t N>
class Filiter{
public:
  std::vector<double> a;
  std::vector<double> b;
  std::deque<Eigen::Matrix<double,N,1>> dataOrigen;
  std::deque<Eigen::Matrix<double,N,1>> dataFiliter;
  unsigned long vectorNum;
  Filiter(){}
  Filiter(const std::vector<double> _a, const std::vector<double> _b){
    a = _a;
    b = _b;
    vectorNum = std::max(a.size(),b.size()) + 2;
  }

  void set(const std::vector<double> _a, const std::vector<double> _b){
    a = _a;
    b = _b;
    vectorNum = std::max(a.size(),b.size()) + 2;
  }


  Eigen::Matrix<double,N,1> compute(Eigen::Matrix<double,N,1> data){

    dataOrigen.push_back(data);
    if(dataOrigen.size() > vectorNum){
      dataOrigen.pop_front();
    }

    Eigen::Matrix<double,N,1> tmpFT = Eigen::MatrixXd::Zero(N,1);
    if(dataOrigen.size() < vectorNum || dataFiliter.size() < vectorNum - 1){
      dataFiliter.push_back(tmpFT);
      return data;
    }

    for(unsigned long i = 0; i < b.size(); i++){
      tmpFT += *(b.begin() + i) * *(dataOrigen.end() - i - 1);
    }

    if(a.size() > 1){
      for(unsigned long i = 1; i < a.size(); i++){
        tmpFT -= *(a.begin() + i) * *(dataFiliter.end() - i);
      }
    }

    dataFiliter.push_back(tmpFT);
    if(dataFiliter.size() > vectorNum){
      dataFiliter.pop_front();
    }
    return tmpFT;
  }
};











template<size_t N>
struct Intent_Force{
private:

public:
  Eigen::Matrix<double, N ,1> Fo; //original force
  Eigen::Matrix<double, N ,1> Ftd; //tool dynamic
  Eigen::Matrix<double, N ,1> Fi; //intent Force
  Eigen::Matrix<double, N ,1> Fvf; //virtual Friction
  Limit<Eigen::Matrix<double, N ,1>> Fl; //limit Force

  Intent_Force(){

  }

  void setOrigin(const Eigen::Matrix<double, N ,1>& _Fo){
    Fo = _Fo;
    Fi = _Fo;
  }

  void setVirtualFriction(const Eigen::Matrix<double, N ,1>& _Fvf){
    Fvf = _Fvf;
  }

  void setLimitForce(const Eigen::Matrix<double, N ,1>& _Fl){
    Fl = _Fl;
  }

  Eigen::Matrix<double,6,1> toolDynamics(const Tool_Args& tool, const State_Cartesian& state){
    Eigen::Matrix<double,3,1> a = state.acc.head(3);
    Eigen::Matrix<double,3,1> w = state.vel.head(3);
    Eigen::Matrix<double,3,1> biasTau = tool.mass * tool.barycenter;
    Eigen::Matrix<double,6,1> force;
    force.head(3) = tool.mass * (a + tool.gravity) + a.cross(biasTau) + w.cross(w.cross(biasTau));
    force.tail(3) = biasTau.cross(a + tool.gravity) + tool.inertia * a + w.cross(tool.inertia * w);
    return force;
  }

  Eigen::Matrix<double, N ,1> offsetToolDynamic(Eigen::Matrix<double, N ,1> _Ftd){
    Ftd = _Ftd;
    Fi = Fi - _Ftd;
  }

  Eigen::Matrix<double, N ,1> offsetHumanDynamic(Eigen::Matrix<double, N ,1> acc){
  }

  Eigen::Matrix<double, N ,1> addVirtualFriction(){
    for(int i=0; i < N; i++){
      if(Fi[i] > Fvf[i])
      {
        Fi[i] = Fi[i] - Fvf[i];
      }else if(Fi[i] < - Fvf[i])
      {
        Fi[i] = Fi[i] + Fvf[i];
      }else{
        Fi[i] = 0;
      }
    }
    return Fi;
  }


  Eigen::Matrix<double,N,1> satLimit(){
    for(int i=0;i<Fi.rows();++i){
      if(Fl.lower[i] > Fl.upper[i]){
        std::cout << "&&&&&&&&&&&&&&&&&& satLimit input min > max &&&&&&&&&&&&&&&&&&\n" << std::endl;
      }
      if(Fi[i] > Fl.upper[i]){
        Fi[i] = Fl.upper[i];
      }else if(Fi[i] < Fl.lower[i]){
        Fi[i] =  Fl.lower[i];
      }
    }
    return Fi;
  }

};

#endif //INTENT_FORCE_H
