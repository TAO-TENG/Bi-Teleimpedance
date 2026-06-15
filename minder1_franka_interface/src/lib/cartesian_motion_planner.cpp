/*
 * @file: cartesian_motion_planner.cpp
 * @author: Delson
 * @date: 6/3/25
 * @brief: cartesian_motion_planner for 1000hz planning
 */
#include "minder1_franka_interface/cartesian_motion_planner.hpp"
#include <franka/model.h>

namespace minder1_franka_interface {
CartesianMotionPlanner::CartesianMotionPlanner(
    const std::array<double, 3> &pid_vel,
    const std::array<double, 3> &pid_acc,
    const rclcpp::Logger &logger,
    const std::shared_ptr<franka::Model> &model) : logger_(logger), model_(model){
    pid_vel_controller_ = std::make_shared<PIDController>(pid_vel[0], pid_vel[1], pid_vel[2]);
    pid_acc_controller_ = std::make_shared<PIDController>(pid_acc[0], pid_acc[1], pid_acc[2]);
    currentP_ = std::make_shared<Eigen::Vector3d>();
    currentQ_ = std::make_shared<Eigen::Quaterniond>();
    currentV_ = std::make_shared<Eigen::Vector3d>();
    currentW_ = std::make_shared<Eigen::Vector3d>();
    currentAV_ = std::make_shared<Eigen::Vector3d>();
    currentAW_ = std::make_shared<Eigen::Vector3d>();

    targetP_ = std::make_shared<Eigen::Vector3d>();
    targetQ_ = std::make_shared<Eigen::Quaterniond>();

    v_target_ = 0.0;
    w_target_ = 0.0;
    a_max_ = 5.0;
    v_max_ = 2.0;
    beta_max_ = 7.0;
    w_max_ = 1.5;
    has_start_state = std::make_shared<bool>(false);
    RCLCPP_INFO_STREAM(logger_, "Cartesian Motion Planner has been initialized.");
}

void CartesianMotionPlanner::setStartState(const franka::RobotState &current_state) {
    Eigen::Matrix4d currentTransformMatrix;
    frankaPoseArrayToEigenMatrix(current_state.O_T_EE, currentTransformMatrix);
    Eigen::Affine3d currentM(currentTransformMatrix);
    *currentP_ = currentM.translation();
    *targetP_ = currentM.translation();
    *currentQ_ = Eigen::Quaterniond(currentM.rotation());
    *targetQ_ = Eigen::Quaterniond(currentM.rotation());
    currentAV_->setZero();
    currentAW_->setZero();

    currentQ_->normalize();
    targetQ_->normalize();

    //calculate actual end effect velocity;
    std::array<double, 7*6> jacobian_array = model_->zeroJacobian(franka::Frame::kEndEffector, current_state);
    Eigen::Map<const Eigen::Matrix<double, 6, 7>> jacobian(jacobian_array.data());
    Eigen::Map<const Eigen::Matrix<double, 7, 1>> dq(current_state.dq.data());
    Eigen::Vector3d v = jacobian.topLeftCorner(3, 7) * dq;
    Eigen::Vector3d w = jacobian.bottomLeftCorner(3, 7) * dq;
    v = v.unaryExpr([](double x) { return (abs(x) < 1e-4) ? 0. : x; });
    w = w.unaryExpr([](double x) { return (abs(x) < 5e-3) ? 0. : x; });

    *currentV_ = v;
    *currentW_ = w;
    v_target_ = 0.0;
    w_target_ = 0.0;

    *has_start_state = true;
}

bool CartesianMotionPlanner::setGoalState(
    const Eigen::Vector3d &target_pos,
    const Eigen::Quaterniond &target_q,
    const double &v_target,
    const double &w_target) {
    if (!*has_start_state) {
        RCLCPP_WARN(logger_, "CartesianMotionPlanner does not have the start state. Goal state set failed.");
        return false;
    }
    if (v_target > v_max_ || w_target > w_max_) {
        RCLCPP_WARN(logger_, "Target linear or angular velocity must be less than the safety limit!");
    }
    *targetP_ = target_pos;
    *targetQ_ = target_q;
    targetQ_->normalize();
    v_target_ = v_max_ * 0.8;
    w_target_ = w_max_ * 0.8;
    return true;
}

bool CartesianMotionPlanner::setGoalState(
    const Eigen::Matrix4d &target_transform_matrix,
    const double &v_target,
    const double &w_target) {
    if (!*has_start_state) {
        RCLCPP_WARN(logger_, "CartesianMotionPlanner does not have the start state. Goal state set failed.");
        return false;
    }
    if (v_target >= v_max_ || w_target >= w_max_) {
        RCLCPP_WARN(logger_, "Target linear or angular velocity must be less than the safety limit!");
        // return false;
    }
    Eigen::Affine3d target_transform(target_transform_matrix);
    *targetP_ = target_transform.translation();
    *targetQ_ = Eigen::Quaterniond(target_transform.rotation());
    targetQ_->normalize();
    v_target_ = v_target;
    w_target_ = w_target;
    return true;
}

void CartesianMotionPlanner::reset() {
    *has_start_state = false;
    *currentV_ << 0.0, 0.0, 0.0;
    *currentW_ << 0.0, 0.0, 0.0;
    *currentAV_ << 0.0, 0.0, 0.0;
    *currentAW_ << 0.0, 0.0, 0.0;
    v_target_ = 0.0;
    w_target_ = 0.0;
}

bool CartesianMotionPlanner::update(double speed_factor) {
    double dt = speed_factor * 1e-3;
    if (dt <= 0.0) {
        RCLCPP_WARN(logger_, "The speed factor must be positive. Motion update skipped.");
        return false;
    }
    if (*has_start_state) {
        //update the position and linear velocity
        Eigen::Vector3d r = *currentP_ - *targetP_;
        double r_s = r.norm();
        double v_s = currentV_->norm();

        Eigen::Vector3d r_u;
        Eigen::Vector3d vt;
        Eigen::Vector3d dv, dv_r, dv_t, dv_adj;
        Eigen::Vector3d a_u;
        Eigen::Vector3d dv_step;
        double vt_s, dv_adj_s;

        // update the position and linear velocity
        if (r_s < 0.5 * a_max_ * dt * dt && v_s < a_max_ * dt) {
            *currentV_ << 0.0, 0.0, 0.0;
            *currentAV_ << 0.0, 0.0, 0.0;
            *currentP_ = *targetP_;
//            RCLCPP_WARN(logger_, "Position update stop.");
        }
        else {
            if (r_s > 1e-6) {
                r_u << r[0]/r_s, r[1]/r_s, r[2]/r_s;
            }
            else if (v_s > 1e-6) {
                r_u << (*currentV_)[0]/v_s, (*currentV_)[1]/v_s, (*currentV_)[2]/v_s;
            }
            else {
                *currentV_ << 0.0, 0.0, 0.0;
                *currentAV_ << 0.0, 0.0, 0.0;
                *currentP_ = *targetP_;
            }
            if (r_s > 1e-6 || v_s > 1e-6) {
                vt_s = std::min(sqrt(2 * a_max_ * r_s) * 0.9, v_target_);
                vt << vt_s * -r_u[0], vt_s * -r_u[1], vt_s * -r_u[2];

                dv = vt - *currentV_;

                double dv_r_s = dv.dot(r_u);
                dv_r << dv_r_s * r_u[0], dv_r_s * r_u[1], dv_r_s * r_u[2];
                dv_t << dv - dv_r;
                dv_adj << dv_r + 2 * dv_t;
                dv_adj_s = dv_adj.norm();

                if (dv_adj_s > 1e-6) {
                    a_u << dv_adj / dv_adj_s;
                }
                else {
                    a_u.setZero();
                }
                dv_step = a_u * a_max_ * dt;
                *currentV_ += dv_step;

                if (currentV_->norm() > v_max_) {
                    Eigen::Vector3d modified_V = *currentV_ * v_max_ / currentV_->norm();
                    *currentAV_ = (modified_V - *currentV_ - dv_step) / dt;
                    *currentV_ = modified_V;
                }
                else *currentAV_ = a_u * a_max_;

                *currentP_ += *currentV_ * dt;
            }
        }

        //update the quaternion and angular velocity
        Eigen::Quaterniond cur_q_normalized = currentQ_->normalized();
        Eigen::Quaterniond tar_q_normalized = targetQ_->normalized();
        Eigen::Vector3d error_angle;
        double angle;
        if (cur_q_normalized.coeffs().dot(tar_q_normalized.coeffs()) < 0.0) {
            cur_q_normalized.coeffs() = -cur_q_normalized.coeffs();
        }
        Eigen::Quaterniond q_diff = tar_q_normalized * cur_q_normalized.conjugate();
        Eigen::Vector3d axis = {q_diff.x(), q_diff.y(), q_diff.z()};
        if (axis.norm() < 1e-6) {
            angle = 0.0;
            axis = {0.0, 0.0, 0.0};
        }
        else {
            angle = 2 * std::acos(q_diff.w());
            axis.normalize();
        }

        error_angle = angle * axis;

        double  w_s = currentW_->norm();

        if (std::abs(angle) < 0.5 * beta_max_ *dt * dt && w_s < beta_max_ * dt) {
            *currentW_ << 0.0, 0.0, 0.0;
            *currentQ_ = *targetQ_;
            *currentAW_ << 0.0, 0.0, 0.0;
        }
        else {
            Eigen::Vector3d angular_vel_setpoint = pid_vel_controller_->update(error_angle, dt);
            if (angular_vel_setpoint.norm() > w_target_) {
                angular_vel_setpoint *= w_target_ / angular_vel_setpoint.norm();
            }
            Eigen::Vector3d angular_vel_error = angular_vel_setpoint - *currentW_;
            Eigen::Vector3d angular_acc_setpoint = pid_acc_controller_->update(angular_vel_error, dt);
            double acc_s = angular_acc_setpoint.norm();
            if (acc_s > beta_max_) {
                angular_acc_setpoint *= beta_max_ / acc_s;
            }

            (*currentW_) += angular_acc_setpoint * dt;
            w_s = currentW_->norm();

            if (w_s > w_max_) {
                Eigen::Vector3d modified_AW;
                modified_AW = (*currentW_) * w_max_ / w_s;
                *currentAW_ = (modified_AW - *currentW_ - angular_acc_setpoint * dt) / dt;
            }
            else *currentAW_ = angular_acc_setpoint;

            Eigen::Quaterniond current_angular_velocity_q ={0, (*currentW_)[0], (*currentW_)[1], (*currentW_)[2]};
            Eigen::Quaterniond half_omega_dt = {current_angular_velocity_q.w() * (dt / 2),
                                                 current_angular_velocity_q.x() * (dt / 2),
                                                 current_angular_velocity_q.y() * (dt / 2),
                                                 current_angular_velocity_q.z() * (dt / 2)};
            Eigen::Quaterniond q_dot = half_omega_dt * cur_q_normalized;
            cur_q_normalized = cur_q_normalized.coeffs() + q_dot.coeffs();
            cur_q_normalized.normalize();
            *currentQ_ = cur_q_normalized;
        }

        return true;
    }
    else {
        RCLCPP_WARN(logger_, "The cartesian motion planner doesn't have start state. Motion update skipped.");
        return false;
    }
}

bool CartesianMotionPlanner::getOutput(CartesianMotionOutput &output) const {
    if (*has_start_state) {
        output.currentP = (*currentP_);
        output.currentQ = (*currentQ_);
        output.currentV = (*currentV_);
        output.currentW = (*currentW_);
        output.currentAV = (*currentAV_);
        output.currentAW = (*currentAW_);
        return true;
    }
    else {
        RCLCPP_WARN(logger_, "The cartesian motion planner doesn't have start state. Get output failed");
        return false;
    }
}

bool CartesianMotionPlanner::isReady() const {
    return *has_start_state;
}
}
