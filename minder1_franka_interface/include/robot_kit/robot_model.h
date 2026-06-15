#ifndef ROBOT_MODEL_H
#define ROBOT_MODEL_H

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
#include <robot_kit/robot_tool.h>
#include <robot_kit/robot_state.h>

#define MAX(a,b) (((a)-(b)<=0)?(b):(a))
#define MIN(a,b) (((a)-(b)<=0)?(a):(b))


enum State_Module
{
  actual,
  desired,
  commond,
  all,
  none
};


template<typename T>
struct State_Stream{
public:
  std::shared_ptr<T> actual;
  std::shared_ptr<T> desired;
  std::shared_ptr<T> commond;
  size_t earlyActualNum = 0;
  size_t earlyDesiredNum = 0;
  size_t earlyCommondNum = 0;
  std::shared_ptr<std::deque<T>> earlyActual;
  std::shared_ptr<std::deque<T>> earlyDesired;
  std::shared_ptr<std::deque<T>> earlyCommond;

  State_Stream(){}

  ~State_Stream(){}

  void active(State_Module module, size_t _earlyNum = 0)
  {
    switch(module)
    {
    case State_Module::actual:
      if(!actual)
        actual.reset( new T);

      if(_earlyNum != 0 && !earlyActual)
      {
        earlyActual.reset( new std::deque<T>);
        earlyActualNum = _earlyNum;
      }

      break;
    case State_Module::desired:
      if(!desired)
        desired.reset( new T);
      if(_earlyNum != 0 && !earlyDesired){
        earlyDesired.reset( new std::deque<T>);
        earlyDesiredNum = _earlyNum;
      }

      break;
    case State_Module::commond:
      if(!commond)
        commond.reset( new T);
      if(_earlyNum != 0 && !earlyCommond){
        earlyCommond.reset( new std::deque<T>);
        earlyCommondNum = _earlyNum;
      }
      break;
    case all:
      active({State_Module::actual,State_Module::desired,State_Module::commond},{_earlyNum,_earlyNum,_earlyNum});
      break;
    default:
      break;
    }
  }

  void delate()
  {
    //to do
  }

  void active(std::initializer_list<State_Module> moduleList,std::initializer_list<size_t> earlyNumList = {})
  {
    std::vector<size_t> numTmp;
    for (auto& earlyNum : earlyNumList) {
      numTmp.push_back(earlyNum);
    }
    while(numTmp.size() < moduleList.size()){
      numTmp.push_back(0);
    }
    int i=0;
    for (auto& mean : moduleList){
      active(mean,numTmp.at(i));
      i++;
    }
  }
  void update()
  {
    if(earlyActual)
    {
      while((*earlyActual).size() >= earlyActualNum)
      {
        (*earlyActual).pop_back();
      }
      (*earlyActual).push_front(*actual);
    }

    if(earlyDesired)
    {
      while((*earlyDesired).size() >= earlyDesiredNum)
      {
        (*earlyDesired).pop_back();
      }
      (*earlyDesired).push_front(*desired);
    }

    if(earlyCommond)
    {
      while((*earlyCommond).size() >= earlyCommondNum)
      {
        (*earlyCommond).pop_back();
      }
      (*earlyCommond).push_front(*commond);
    }
  }

};



enum Robot_Module
{
  joint,
  nullSpace,
  base,
  flange,
  tcp,
  tool,
  robotModule
};


template<size_t N>
struct Robot_State {
public:

  bool jointActive = false;
  std::shared_ptr<State_Stream<State_Joint<N>>> joint;

  bool nullSpaceActive = false;
  std::shared_ptr<State_Stream<State_Joint<N>>> nullSpace;

  bool baseActive = false;
  std::shared_ptr<State_Stream<State_Cartesian>> base;

  bool flangeActive = false;
  std::shared_ptr<State_Stream<State_Cartesian>> flange;

  bool tcpActive = false;
  std::shared_ptr<State_Stream<State_Cartesian>> tcp;

  bool toolActive = false;
  std::shared_ptr<Tool> tool;
  std::shared_ptr<std::map<std::string, State_Stream<State_Cartesian>>> tcps;
  std::shared_ptr<State_Stream<State_Cartesian>> tgc;

  Robot_State()
  {

  }

  ~Robot_State()
  {

  }

  void activeMoudle(Robot_Module module, std::initializer_list<State_Module> StateTypeList = {}, std::initializer_list<size_t> earlyNumList = {})
  {
    switch(module)
    {
    case Robot_Module::joint:
      if(!joint)
        joint.reset(new State_Stream<State_Joint<N>>);
      (*joint).active(StateTypeList, earlyNumList);
      jointActive = true;
      break;
    case Robot_Module::nullSpace:
      if(!nullSpace)
        nullSpace.reset(new State_Stream<State_Joint<N>>);
      (*nullSpace).active(StateTypeList, earlyNumList);
      nullSpaceActive = true;
      break;
    case Robot_Module::base:
      if(!base)
        base.reset(new State_Stream<State_Cartesian>);
      (*base).active(StateTypeList, earlyNumList);
      baseActive = true;
      break;
    case Robot_Module::flange:
      if(!flange)
        flange.reset(new State_Stream<State_Cartesian>);
      (*flange).active(StateTypeList, earlyNumList);
      flangeActive = true;
      break;
      case Robot_Module::tcp:
        if(!tcp)
          tcp.reset(new State_Stream<State_Cartesian>);
      (*tcp).active(StateTypeList, earlyNumList);
      tcpActive = true;
      break;
    case Robot_Module::tool:
      if(!tool)
        tool.reset(new Tool);
      if(!tcps)
        tcps.reset(new std::map<std::string, State_Stream<State_Cartesian>>);
      tgc.reset(new State_Stream<State_Cartesian>);
    (*tgc).active(StateTypeList, earlyNumList);
      toolActive = true;
      break;
    default:
      break;
    }
  }

  bool addtcp(std::string tcpName, std::initializer_list<State_Module> StateTypeList = {}, std::initializer_list<size_t> earlyNumList = {})
  {
    State_Stream<State_Cartesian> tmp;
    auto it = tcps->insert(std::pair<std::string, State_Stream<State_Cartesian>>(tcpName,tmp)).first;
    it->second.active(StateTypeList, earlyNumList);
    return true;
  }

  virtual void init()
  {
  }

  virtual void transState()
  {

  }

  virtual void transDesired()
  {

  }

  virtual void transCommond()
  {

  }

  virtual void updateState()
  {

  }

  virtual void recordState()
  {

  }
};




#endif //ROBOT_MODEL_H
