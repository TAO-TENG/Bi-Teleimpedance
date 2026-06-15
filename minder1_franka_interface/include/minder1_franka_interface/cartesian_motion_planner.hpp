// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#ifndef CARTESIAN_MOTION_PLANNER_H
#define CARTESIAN_MOTION_PLANNER_H

#include <array>
#include <memory>
#include <Eigen/Core>
#include <franka/robot_state.h>
#include <franka/robot.h>
#include <minder1_franka_interface/utils.hpp>
namespace minder1_franka_interface {

struct CartesianMotionOutput {
    Eigen::Vector3d currentP;
    Eigen::Vector3d currentV;
    Eigen::Quaterniond currentQ;
    Eigen::Vector3d currentW;
    Eigen::Vector3d currentAV;
    Eigen::Vector3d currentAW;
};

class PIDController {
public:
    PIDController(double kp, double ki, double kd)
        : kp_(kp), ki_(ki), kd_(kd), integral_{0.0, 0.0, 0.0}, previous_error_{0.0, 0.0, 0.0} {}

    Eigen::Vector3d update(const Eigen::Vector3d &error, double dt) {
        for (int i = 0; i < 3; ++i) {
            integral_[i] += error[i] * dt;
        }
        Eigen::Vector3d derivative;
        for (int i = 0; i < 3; ++i) {
            derivative[i] = (error[i] - previous_error_[i]) / dt;
        }

        Eigen::Vector3d pid_output;
        for (int i = 0; i < 3; ++i) {
            pid_output[i] = kp_ * error[i] + ki_ * integral_[i] + kd_ * derivative[i];
        }

        previous_error_ = error;
        return pid_output;
    }

private:
    double kp_, ki_, kd_;
    Eigen::Vector3d integral_;
    Eigen::Vector3d previous_error_;
};

class CartesianMotionPlanner {
public:
    CartesianMotionPlanner() = delete;
    CartesianMotionPlanner(
        const std::array<double, 3> &pid_vel,
        const std::array<double, 3> &pid_acc,
        const rclcpp::Logger &logger,
        const std::shared_ptr<franka::Model> &model);
    void setStartState(const franka::RobotState &current_state);
    bool setGoalState(
        const Eigen::Vector3d &target_pos,
        const Eigen::Quaterniond &target_q,
        const double &v_target,
        const double &w_target);
    bool setGoalState(const Eigen::Matrix4d &target_transform_matrix,
                      const double &v_target,
                      const double &w_target);
    bool update(double speed_factor);
    void reset();
    bool getOutput(CartesianMotionOutput &output) const;
    bool isReady() const;
private:
    std::shared_ptr<PIDController> pid_vel_controller_;
    std::shared_ptr<PIDController> pid_acc_controller_;

    rclcpp::Logger logger_;
    std::shared_ptr<franka::Model> model_;

    std::shared_ptr<Eigen::Vector3d> currentV_;
    std::shared_ptr<Eigen::Vector3d> currentW_;
    std::shared_ptr<Eigen::Vector3d> currentP_;
    std::shared_ptr<Eigen::Quaterniond> currentQ_;
    std::shared_ptr<Eigen::Vector3d> currentAV_;
    std::shared_ptr<Eigen::Vector3d> currentAW_;

    std::shared_ptr<Eigen::Vector3d> targetP_;
    std::shared_ptr<Eigen::Quaterniond> targetQ_;

    std::shared_ptr<bool> has_start_state;

    double v_max_;
    double a_max_;
    double w_max_;
    double beta_max_;
    double v_target_;
    double w_target_;
};
}

#endif //CARTESIAN_MOTION_PLANNER_H



