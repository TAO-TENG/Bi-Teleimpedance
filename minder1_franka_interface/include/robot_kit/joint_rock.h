#ifndef JOINT_ROCK
#define JOINT_ROCK
#include <rclcpp/rclcpp.hpp>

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
#include <robot_kit/pose.h>
#include <termios.h>
#include <mutex>
#include <thread>
#include <imp/imp_controller.h>
#include <robot_kit/common_tools.h>

template <size_t N>
class Joint_Rock{
public:
  bool startFlag;
  bool endFlag;

  Eigen::Matrix<double,N,1> initPosition;
  Eigen::Matrix<double,N,1> initTorque;
  Eigen::Matrix<double,N,1> endPosition;
  Eigen::Matrix<double,N,1> endTorque;

  Eigen::Matrix<double,N,1> startTorqueCondition;
  Eigen::Matrix<double,N,1> endPositionCondition;
  Eigen::Matrix<double,N,1> endTorqueCondition;
  Eigen::Matrix<double,N,1> velCondition;


  State<N> desiredState;

  int movingJoint;
  bool over;
  Eigen::Matrix<bool,N,1> rockedFalg;
  Eigen::Matrix<bool,N,1> endFalg;
  Eigen::Matrix<double,N,1> moveTime;
  Eigen::Matrix<double,N,1> stopTime;

  Impedance<N> imp;
  Impedance_Parameters impMaxPara[N];

  TimerClock timer;

  Eigen::Matrix<double,N,1>  sinAmplitude;
  Eigen::Matrix<double,N,1>  sinPeriod;

  Joint_Rock(){
    Eigen::Matrix<double,N,1> I;
    I.fill(1);
    startTorqueCondition = I * 2.5;
    endTorqueCondition = I * 1.5;
    endPositionCondition = I * 0.05;
    velCondition = I * 0.1;
    sinAmplitude = I * 15 /180.0 * M_PI;
    sinAmplitude[1] = 10 / 180.0 * M_PI;
    sinAmplitude[4] = 30 / 180.0 * M_PI;
    sinAmplitude[5] = 20 / 180.0 * M_PI;
    sinAmplitude[6] = 30 / 180.0 * M_PI;
    sinPeriod = I * 3;
    sinPeriod[0] = 3.5;
    sinPeriod[1] = 3.5;
    sinPeriod[3] = 3.5;
    sinPeriod[4] = 3;
    sinPeriod[6] = 3.5;

    movingJoint = N;

    desiredState.vel.fill(0);
    desiredState.acc.fill(0);
    desiredState.force.fill(0);
    rockedFalg.fill(false);
    endFalg.fill(false);
    over = false;
    startFlag = false;

    moveTime = sinPeriod * 3;
    stopTime = I;

    imp.K().fill(0);
    imp.D().fill(0);
    imp.H().fill(std::numeric_limits<double>::max());
    impMaxPara[0].setHDK(2.5,140,1500);
    impMaxPara[1].setHDK(3,150,1500);
    impMaxPara[2].setHDK(1.5,100,1000);
    impMaxPara[3].setHDK(1,70,800);
    impMaxPara[4].setHDK(0.4,40,300);
    impMaxPara[5].setHDK(0.3,14,150);
    impMaxPara[6].setHDK(0.2,10,100);
  }

  bool init(Eigen::Matrix<double,N,1> actualPosition, Eigen::Matrix<double,N,1> controlTorque){
    for(int i=0; i<N ; ++i){
      if(startFlag){
        return startFlag;
      }else if(std::abs(controlTorque[i]) > startTorqueCondition[i]){
        startFlag = false;
        return startFlag;
      }
    }
    startFlag = true;
    initPosition = actualPosition;
    desiredState.position = actualPosition;
    initTorque = controlTorque;
    return startFlag;
  }

  Eigen::Matrix<double,N,1> sinMove(State<N>* actualState){
    Eigen::Matrix<double,N,1> ret;
    if(startFlag && (movingJoint < 0 || over)){
      desiredState.position = initPosition;
      ret = imp.KDForce(&desiredState, actualState);
      return ret;
    }else if(!startFlag){
      desiredState.position = actualState->position;
      ret = imp.KDForce(&desiredState, actualState);
      return ret;
    }else if(movingJoint >= N){//
      movingJoint = movingJoint-1;
      timer.update();
    }else if(movingJoint < N && endFalg[movingJoint]){
      movingJoint--;
      timer.update();
    }

    double duration = timer.getTimerSecond();
    int j = movingJoint;
    if(j < 0){
      desiredState.position = initPosition;
      ret = imp.KDForce(&desiredState, actualState);
      return ret;
    }
    if(!rockedFalg[j]){
      if(duration < moveTime[j]){
        desiredState.position[j] = initPosition[j]
            + std::sin(2 * M_PI * duration / sinPeriod[j]) * sinAmplitude[j];
      }else if(duration < moveTime[j] + stopTime[j]){
        desiredState.position[j] = initPosition[j];
      }else{
        rockedFalg[j] = true;
        timer.update();
      }
    }else{
      if(duration < stopTime[j] && std::abs(actualState->position[j] - initPosition[j]) < endPositionCondition[j] && std::abs(actualState->vel[j]) < velCondition[j]){
        endFalg[j] = true;
        desiredState.position[j] = initPosition[j];
      }else if(duration < stopTime[j]){
        desiredState.position[j] = initPosition[j];
      }else if(duration < stopTime[j] + sinPeriod[j]){
        desiredState.position[j] = initPosition[j]
            + std::sin(2 * M_PI * duration / sinPeriod[j]) * sinAmplitude[j];
      }else{
        desiredState.position[j] = initPosition[j];
        timer.update();
      }
    }
    //    std::cout << " desiredState.position  " << desiredState.position.transpose() << std::endl;
    return imp.KDForce(&desiredState, actualState);
  }

  bool stop(Eigen::Matrix<double,N,1> actualPosition, Eigen::Matrix<double,N,1> controlTorque){
    if(over) return over;
    over = true;
    for(int i=0; i<N ; ++i){
      if(!endFalg[i]){
        over = false;
        return over;
      }
    }
    for(int i=0; i<N ; ++i){
      if(std::abs(controlTorque[i]) > endTorqueCondition[i] || std::abs(actualPosition[i] - initPosition[i]) > endPositionCondition[i]){
        imp.K()[i] = std::min(imp.K()[i]+0.5, impMaxPara[i].K);
        double dD1 = 2 * std::sqrt(imp.K()[i] * impMaxPara[i].H) - imp.D()[i];
        double dD2 = 0.08;
        double dD = std::min(dD1,dD2);
        imp.D()[i] = dD + imp.D()[i];
        imp.D()[i] = std::min(imp.D()[i], impMaxPara[i].D);
      }
      over = false;
    }
//    if(!over){
//      std::cout << "controlTorque " << controlTorque.transpose() << std::endl;
//      std::cout << "actualPosition - initPosition  " << (actualPosition - initPosition).transpose() << std::endl;
//    std::cout << "endTorqueCondition " << endTorqueCondition.transpose() << std::endl;
//    std::cout << "endPositionCondition " << endPositionCondition.transpose() << std::endl;
//    }
    over = true;
    endPosition = actualPosition;
    endTorque = controlTorque;
    return over;
  }

  //  Eigen::Matrix<double,N,1> adjustJoit(){

  //  }

};


#endif //JOINT_ROCK
