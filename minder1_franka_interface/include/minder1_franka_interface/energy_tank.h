#ifndef MINDER1_FRANKA_INTERFACE_ENERGY_TANK_H
#define MINDER1_FRANKA_INTERFACE_ENERGY_TANK_H
#include <rclcpp/rclcpp.hpp>
#include "eigen3/Eigen/Core"
#include "eigen3/Eigen/Geometry"
#include <array>
#include <memory>
#include <Eigen/Core>
#include <franka/robot_state.h>
#include <franka/robot.h>
#include <minder1_franka_interface/utils.hpp>
#include <numbers>
#include <geometry_msgs/msg/vector3.h>
constexpr double dt = 0.001;
namespace minder1_franka_interface {
class EnergyTank {
public:
    using Vector3 = geometry_msgs::msg::Vector3;
    EnergyTank() = delete;

    EnergyTank(
        const double &cartesian_dynamic_energy,
        const double &cartesian_elastic_potential_energy,
        const double &admittance_dynamic_energy,
        const double &admittance_elastic_potential_energy,
        const double &energy_lower_bound,
        const double &delta_energy,
        const double &power_port1_max,
        const double &power_port2_max,
        const double &power_port3_max,
        const double &k);

    EnergyTank(
        const Eigen::Matrix<double, 6, 1>& x_d_max,
        const Eigen::Matrix<double, 6, 6>& k_x,
        const Eigen::Matrix<double, 6, 1>& x_d_dot_max,
        const Eigen::Matrix<double, 6, 6>& m_c,
        const Eigen::Matrix<double, 6, 1>& x_a_max,
        const Eigen::Matrix<double, 6, 6>& k_a,
        const Eigen::Matrix<double, 6, 1>& x_a_dot_max,
        const Eigen::Matrix<double, 6, 6>& m_a,
        const double &energy_lower_bound,
        const double &delta_energy,
        const double &power_port1_max,
        const double &power_port2_max,
        const double &power_port3_max,
        const double &k);

    void update_state_variables(
        const Eigen::Matrix<double, 6, 1>& x_d_dot,
        const Eigen::Matrix<double, 6, 1>& F_d,
        const Eigen::Matrix<double, 6, 1>& x_dp_dot,
        const Eigen::Matrix<double, 6, 1>& F_ext,
        const Eigen::Matrix<double, 6, 1> &x_dot_cartesian_error,
        const Eigen::Matrix<double, 6, 1> &x_dot_admittance_error,
        const Eigen::Matrix<double, 6, 6>& damp_c,
        const Eigen::Matrix<double, 6, 6>& damp_a,
        const double &reliability) const;

    void update_state_variables(
        const Eigen::Matrix<double, 6, 1>& x_d_dot,
        const Eigen::Matrix<double, 6, 1>& F_d,
        const Eigen::Matrix<double, 6, 1>& x_dp_dot,
        const Eigen::Matrix<double, 6, 1>& F_ext,
        const Eigen::Matrix<double, 6, 1> &x_dot_cartesian_error,
        const Eigen::Matrix<double, 6, 1> &x_dot_admittance_error,
        const Eigen::Matrix<double, 3, 3>& damp_c_pos,
        const Eigen::Matrix<double, 3, 3>& damp_c_rot,
        const Eigen::Matrix<double, 6, 6>& damp_a,
        const double &reliability) const;

    bool get_wrench_coefficient(double &wrench_coefficient) const;
    bool get_twist_coefficient(double &twist_coefficient) const;
    void get_coefficient_msg(Vector3 &msg) const;
    void get_lambda_msg(Vector3 &msg) const;
    void get_port_power_msg(Vector3 &msg) const;
    void reset() const;

private:
    std::shared_ptr<double> energy_lower_bound_;
    std::shared_ptr<double> energy_upper_bound_;
    std::shared_ptr<double> delta_energy_;
    std::shared_ptr<double> energy_level_;

    std::shared_ptr<double> x_t_;
    std::shared_ptr<double> x_t_dot_;

    std::shared_ptr<double> alpha_t_;
    std::shared_ptr<double> beta_t_;
    std::shared_ptr<double> gamma_t_;
    std::shared_ptr<double> eta_t_;

    std::shared_ptr<double> passivity_observer_;

    std::shared_ptr<double> lambda1_;
    std::shared_ptr<double> lambda2_;
    std::shared_ptr<double> lambda3_;

    std::shared_ptr<double> power_port1_;
    std::shared_ptr<double> power_port2_;
    std::shared_ptr<double> power_port3_;

    std::shared_ptr<double> power_port1_max_;
    std::shared_ptr<double> power_port2_max_;
    std::shared_ptr<double> power_port3_max_;

    std::shared_ptr<double> damping_energy_loss_;

    std::shared_ptr<double> k_;
    std::shared_ptr<double> wrench_coefficient_;
    std::shared_ptr<double> twist_coefficient_;
    std::shared_ptr<std::mutex> mtx_;
};
}

#endif //MINDER1_FRANKA_INTERFACE_ENERGY_TANK_H