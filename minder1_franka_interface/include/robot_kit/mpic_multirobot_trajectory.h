#ifndef MPIC_MULTIROBOT_TRAJECTORY
#define MPIC_MULTIROBOT_TRAJECTORY

#include <eigen3/Eigen/Dense>
#include <iostream>
#include <vector>
#include <deque>
#include <map>
#include <set>
#include <forward_list>
#include <memory>
#include <initializer_list>
#include <eigen3/Eigen/Geometry>
#include <robot_kit/pose.h>
#include <termios.h>
#include <mutex>
#include <thread>
#include "ruckig/ruckig.hpp"
#include "robot_kit/mpic_trajectory.h"


template <size_t N>
class Cartesian_MultiRobot_trajectory{

private:

    std::vector<Cartesian_Trajectory> CT_v;
public:

    Cartesian_MultiRobot_trajectory(double _steps_time, double _horizon_num) {
        for (int i = 0; i < N; i++) {
            CT_v.push_back(Cartesian_Trajectory(_steps_time, _horizon_num));
        }
    }

    void addTrajectory(int i, Pose _pose, double _vel_t, double _acc_t, double _J_t, double _vel_r, double _acc_r, double _J_r, Eigen::Matrix<double,6,1> _F_r)
    {
        // 同步太难写了，放弃了， 以后再写吧
    }


};

#endif //MPIC_MULTIROBOT_TRAJECTORY
