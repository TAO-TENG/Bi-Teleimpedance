/*
* @file: admittance_controller.h
 * @author: Delson
 * @date: 6/17/25
 * @brief: admittance controller
 */

#ifndef ADMITTANCE_CONTROLLER_H
#define ADMITTANCE_CONTROLLER_H
#include <rclcpp/rclcpp.hpp>
#include "eigen3/Eigen/Core"
#include "eigen3/Eigen/Geometry"
#include "eigen3/Eigen/Dense"
namespace minder1_franka_interface{
/**
 * @struct  AdmittanceState
 * @brief   A struct for saving the internal model state of AdmittanceController
 */
struct AdmittanceState {
    Eigen::Vector3d xa_pos;
    Eigen::Vector3d xa_dot_pos;
    Eigen::Vector3d xa_rot;
    Eigen::Vector3d xa_dot_rot;
    Eigen::Vector3d xa_ddot_pos;
    Eigen::Vector3d xa_ddot_rot;
};

struct AdmittanceControllerOutput {
    Eigen::Vector3d xa_pos;
    Eigen::Quaterniond xa_quat;
    Eigen::Vector3d xa_dot_pos;
    Eigen::Vector3d xa_dot_rot;
    Eigen::Vector3d xa_ddot_pos;
    Eigen::Vector3d xa_ddot_rot;
};

/**
 * @struct  AdmittanceController
 * @brief   Implements an admittance control algorithm for robot motion.
 * The AdmittanceController class is designed to compute the desired motion of a robot
 * based on external forces and torques acting on it. The controller uses parameters
 * such as mass, damping, and stiffness to calculate the robot's response to external inputs.
 *
 * This class supports both translational and rotational admittance control and provides
 * methods to update the state, reset the controller, and retrieve the current state.
 *
 * @note    The controller assumes a fixed time step `dt` of 0.001 seconds and a
 *          6 degrees of freedom (DOF) system.
 */
class AdmittanceController {
public:
    AdmittanceController() = delete;

    AdmittanceController(
        const std::array<double, 6> &mass,
        const std::array<double, 6> &damping,
        const std::array<double, 6> &K,
        const rclcpp::Logger &logger);
    bool getstate(AdmittanceState &admittance_state) const;

    void setStartState(
        const Eigen::VectorXd &reference_pose,
        const Eigen::VectorXd &real_pose,
        const Eigen::VectorXd &real_twist,
        const Eigen::VectorXd &reference_twist) const;

    void setStartState(
        const Eigen::Vector3d &reference_pos,
        const Eigen::Quaterniond &reference_q,
        const Eigen::Vector3d &real_pos,
        const Eigen::Quaterniond &real_q,
        const Eigen::VectorXd &real_twist,
        const Eigen::VectorXd &reference_twist
        ) const;
    void reset();

    bool is_ready() const;

    bool update(
        const Eigen::Vector3d &desired_force,
        const Eigen::Vector3d &desired_torque,
        const Eigen::Vector3d &external_force,
        const Eigen::Vector3d &external_torque) const;

    bool update(
        const Eigen::Vector3d &desired_force,
        const Eigen::Vector3d &desired_torque,
        const Eigen::Vector3d &external_force,
        const Eigen::Vector3d &external_torque,
        const Eigen::Vector3d &reference_pos,
        const Eigen::Quaterniond &reference_quat,
        AdmittanceControllerOutput &output) const;

    bool update(
        const Eigen::Vector3d &desired_force,
        const Eigen::Vector3d &desired_torque,
        const Eigen::Vector3d &external_force,
        const Eigen::Vector3d &external_torque,
        const Eigen::Vector3d &reference_pos,
        const Eigen::Quaterniond &reference_quat,
        const Eigen::Vector3d &reference_dot_pos,
        const Eigen::Vector3d &reference_dot_rot,
        const Eigen::Vector3d &reference_ddot_pos,
        const Eigen::Vector3d &reference_ddot_rot,
        AdmittanceControllerOutput &output) const;

    void reset_parameter(const std::array<double, 6> &mass,
                         const std::array<double, 6> &damping,
                         const std::array<double, 6> &k);

    void get_parameter(std::array<double, 6> &mass,
                       std::array<double, 6> &damping,
                       std::array<double, 6> &k);

    Eigen::Matrix<double, 6, 6> get_mass_matrix() const;
    Eigen::Matrix<double, 6, 6> get_damping_matrix() const;
    Eigen::Matrix<double, 6, 6> get_stiffness_matrix() const;
private:
    static constexpr double dt = 0.001;
    static constexpr size_t dof = 6;
    rclcpp::Logger logger_;
    std::shared_ptr<bool> has_start_state_;
    // ---WRENCH--- //
    std::shared_ptr<Eigen::Vector3d> external_force_;
    std::shared_ptr<Eigen::Vector3d> external_torque_;
    std::shared_ptr<Eigen::Vector3d> desired_force_;
    std::shared_ptr<Eigen::Vector3d> desired_torque_;
    // ---ADMITTANCE PARAMETERS---//
    std::shared_ptr<Eigen::Vector3d> pos_mass_;
    std::shared_ptr<Eigen::Vector3d> pos_damping_;
    std::shared_ptr<Eigen::Vector3d> rot_mass_;
    std::shared_ptr<Eigen::Vector3d> rot_damping_;
    std::shared_ptr<Eigen::Vector3d> pos_K_;
    std::shared_ptr<Eigen::Vector3d> rot_K_;
    // ---OUTPUT--- //
    std::shared_ptr<Eigen::Vector3d> xa_pos_;
    std::shared_ptr<Eigen::Vector3d> xa_rot_;
    std::shared_ptr<Eigen::Vector3d> xa_dot_pos_;
    std::shared_ptr<Eigen::Vector3d> xa_dot_rot_;
    // ---ACCELERATION--- //
    std::shared_ptr<Eigen::Vector3d> xa_ddot_pos_;
    std::shared_ptr<Eigen::Vector3d> xa_ddot_rot_;

    bool calculate_translate_(const Eigen::Vector3d &force_error) const;
    bool calculate_rotate_(const Eigen::Vector3d &torque_error) const;
};
};
#endif //ADMITTANCE_CONTROLLER_H
