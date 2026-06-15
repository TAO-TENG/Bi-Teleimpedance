#include "minder1_franka_interface/energy_tank.h"

namespace minder1_franka_interface {
    EnergyTank::EnergyTank(
        const double &cartesian_dynamic_energy,
        const double &cartesian_elastic_potential_energy,
        const double &admittance_dynamic_energy,
        const double &admittance_elastic_potential_energy,
        const double &energy_lower_bound,
        const double &delta_energy,
        const double &power_port1_max,
        const double &power_port2_max,
        const double &power_port3_max,
        const double &k) {
        assert(
            energy_lower_bound > 0.0
            && delta_energy > 0.0
            && power_port1_max > 0.0
            && power_port2_max > 0.0
            && power_port3_max > 0.0);

        energy_lower_bound_ = std::make_shared<double>(energy_lower_bound);
        delta_energy_ = std::make_shared<double>(delta_energy);
        //Calculate the energy upper bound
        energy_upper_bound_ = std::make_shared<double>(
            *energy_lower_bound_
            + cartesian_dynamic_energy
            + cartesian_elastic_potential_energy
            + admittance_dynamic_energy
            + admittance_elastic_potential_energy);
        energy_level_ = std::make_shared<double>(*energy_upper_bound_);

        // Initialize x_t and x_t_dot
        x_t_ = std::make_shared<double>(std::sqrt(*energy_level_ * 2));
        x_t_dot_ = std::make_shared<double>(0.0);

        //Initialize alpha, beta, gamma, lambda and power_port
        alpha_t_ = std::make_shared<double>(1.0);
        beta_t_ = std::make_shared<double>(0.0);
        gamma_t_ = std::make_shared<double>(0.0);
        eta_t_ = std::make_shared<double>(0.0);
        lambda1_ = std::make_shared<double>(0.0);
        lambda2_ = std::make_shared<double>(0.0);
        lambda3_ = std::make_shared<double>(0.0);
        power_port1_ = std::make_shared<double>(0.0);
        power_port2_ = std::make_shared<double>(0.0);
        power_port3_ = std::make_shared<double>(0.0);
        power_port1_max_ = std::make_shared<double>(power_port1_max);
        power_port2_max_ = std::make_shared<double>(power_port2_max);
        power_port3_max_ = std::make_shared<double>(power_port3_max);

        // Passivity Observer
        passivity_observer_ = std::make_shared<double>(0.0);

        // Damping loss
        damping_energy_loss_ = std::make_shared<double>(0.0);

        // Parameter for calculation of eta
        k_ = std::make_shared<double>(k);

        // Coefficients of the desired wrench for admittance controller and twist for cartesian impedance controller
        wrench_coefficient_ = std::make_shared<double>(1.0);
        twist_coefficient_ = std::make_shared<double>(1.0);

        mtx_= std::make_shared<std::mutex>();
    }

    EnergyTank::EnergyTank(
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
        const double &k) {
        assert(
            energy_lower_bound > 0.0
            && delta_energy > 0.0
            && power_port1_max > 0.0
            && power_port2_max > 0.0
            && power_port3_max > 0.0);

        energy_lower_bound_ = std::make_shared<double>(energy_lower_bound);
        delta_energy_ = std::make_shared<double>(delta_energy);
        //Calculate the energy upper bound
        double term1 = x_d_max.transpose() * k_x * x_d_max;
        double term2 = x_d_dot_max.transpose() * m_c * x_d_dot_max;
        double term3 = x_a_max.transpose() * k_a * x_a_max;
        double term4 = x_a_dot_max.transpose() * m_a * x_a_dot_max;
        energy_upper_bound_ = std::make_shared<double>(*energy_lower_bound_ + term1 + term2 + term3 + term4);
        energy_level_ = std::make_shared<double>(*energy_upper_bound_);

        // Initialize x_t and x_t_dot
        x_t_ = std::make_shared<double>(std::sqrt(*energy_level_ * 2));
        x_t_dot_ = std::make_shared<double>(0.0);

        //Initialize alpha, beta, gamma, lambda and power_port
        alpha_t_ = std::make_shared<double>(1.0);
        beta_t_ = std::make_shared<double>(0.0);
        gamma_t_ = std::make_shared<double>(0.0);
        eta_t_ = std::make_shared<double>(0.0);
        lambda1_ = std::make_shared<double>(0.0);
        lambda2_ = std::make_shared<double>(0.0);
        lambda3_ = std::make_shared<double>(0.0);
        power_port1_ = std::make_shared<double>(0.0);
        power_port2_ = std::make_shared<double>(0.0);
        power_port3_ = std::make_shared<double>(0.0);
        power_port1_max_ = std::make_shared<double>(power_port1_max);
        power_port2_max_ = std::make_shared<double>(power_port2_max);
        power_port3_max_ = std::make_shared<double>(power_port3_max);

        // Passivity Observer
        passivity_observer_ = std::make_shared<double>(0.0);

        // Damping loss
        damping_energy_loss_ = std::make_shared<double>(0.0);

        // Parameter for calculation of eta
        k_ = std::make_shared<double>(k);

        // Coefficients of the desired wrench for admittance controller and twist for cartesian impedance controller
        wrench_coefficient_ = std::make_shared<double>(1.0);
        twist_coefficient_ = std::make_shared<double>(1.0);

        mtx_= std::make_shared<std::mutex>();
    }

    /**
* @brief [Function for updating the state variables concerning energy tank and power port]
*
* @param[in]  x_d: A 6-element vector: the desired End-Effector pose sent to the cartesian impedance controller for
* tracking. It represents the End-Effector pose in the robot link0 frame.
* @param[in]  F_d: A 6-element vector: the desired wrench applied from the robot End-Effector frame to the environment.
* The input needs to be reversed when it is the desired perceived wrench by the End-Effector and represented in the robot
* link0 frame (e.g. directly output by the dp policy).
* @param[in] x_dp_dot: A 6-element vector: the desired End-Effector velocity sent to the cartesian impedance controller
* for tracking. It represents the End-Effector velocity in the robot link0 frame.
* @param[in] F_ext: A 6-element vector: the perceived wrench at the robot End-Effector from the environment.
* @param[in] x_dot_cartesian_error: A 6-element vector: the velocity error of the cartesian impedance controller.
* @param[in] x_dot_admittance_error: A 6-element vector: the velocity difference of the admittance controller.
* @param[in] damp_a A 6 * 6 matrix: the damping matrix of the cartesian impedance controller
* @param[in] damp_c A 6 * 6 matrix: the damping matrix of the admittance controller
* @param[in] reliability: A double float number between 0 and 1 indicating the reliability of the policy output compared
* to the data distribution which the model tries to fit.
* @return:
* @note: Ensure the frame of reference for all input parameters is robot link0 frame.
* @warning
*/
    void EnergyTank::update_state_variables(
        const Eigen::Matrix<double, 6, 1> &x_d_dot,
        const Eigen::Matrix<double, 6, 1> &F_d,
        const Eigen::Matrix<double, 6, 1> &x_dp_dot,
        const Eigen::Matrix<double, 6, 1> &F_ext,
        const Eigen::Matrix<double, 6, 1> &x_dot_cartesian_error,
        const Eigen::Matrix<double, 6, 1> &x_dot_admittance_error,
        const Eigen::Matrix<double, 6, 6>& damp_c,
        const Eigen::Matrix<double, 6, 6>& damp_a,
        const double &reliability) const {
        assert(reliability > 0.0);

        // 1. calculate port power
        double const power_port1 = x_d_dot.transpose() * F_d;
        double const power_port2 = -x_dp_dot.transpose() * F_ext;
        double const power_port3 = -x_dp_dot.transpose() * F_d;

        {
            std::lock_guard lock(*mtx_);
            *power_port1_ = power_port1;
            *power_port2_ = power_port2;
            *power_port3_ = power_port3;
        }


        // 2. update lambda
        {
            std::lock_guard lock(*mtx_);
            if (power_port1 > *power_port1_max_) {*lambda1_ = *power_port1_max_ / power_port1;}
            else *lambda1_ = 1.0;
            if (power_port2 > *power_port2_max_) {*lambda2_ = *power_port2_max_ / power_port2;}
            else *lambda2_ = 1.0;
            if (power_port3 > *power_port3_max_) {*lambda3_ = *power_port3_max_ / power_port3;}
            else *lambda3_ = 1.0;

            if (*lambda3_ == 1.0) {
                // 三个端口功率都正常
                if (*lambda1_ == 1.0 && *lambda2_ == 1.0) {
                }
                // 端口1或端口2超额:此时端口三被迫降低功率，
                else if (*lambda1_ != 1.0 || *lambda2_ != 1.0) {
                    *lambda3_ = *lambda1_ * *lambda2_;
                }
            }
            else {
                // 只有端口3不正常，此时选择调节x_dp_dot
                if (*lambda1_ == 1.0 && *lambda2_ == 1.0) {
                    *lambda2_ = *lambda3_;
                }
                // 三个端口都不正常，或者端口1/2与端口3不正常：
                // 此时需要比较端口12的系数乘积与端口3的大小，若小则端口三被动完成调整，否则取其中最小的
                else if (*lambda1_ != 1.0 || *lambda2_ != 1.0) {
                    if (*lambda1_ * *lambda2_ <= *lambda3_) {
                        *lambda3_ = *lambda1_ * *lambda2_;
                    }
                    else {
                        if (*lambda2_ != 1.0) {
                            *lambda2_ = *lambda3_ / *lambda1_;
                        }
                        else {
                            *lambda1_ = *lambda3_;
                        }
                    }
                }
            }
        }

        // 3. update Ppo
        *passivity_observer_ = *lambda1_ * power_port1 + *lambda2_ * power_port2 + *lambda3_ * power_port3;

        // 4. update gamma
        if (*passivity_observer_ > 0.0) {*gamma_t_ = 0.0;}
        else *gamma_t_ = 1.0;

        // 5. update eta
        *eta_t_ = std::clamp(1.0 / (1.0 + exp(-*k_ * (reliability - 0.5))), 0.0, 1.0);

        // 6. calculate damping attrition
        *damping_energy_loss_ = (x_dot_cartesian_error.transpose() * (damp_c) *x_dot_cartesian_error +
                    x_dot_admittance_error.transpose() * (damp_a) * x_dot_admittance_error).value();

        // 7. calculate x_t_dot
        *x_t_dot_ = 1.0 / (*x_t_) * *alpha_t_ * (*gamma_t_ - 1) * *passivity_observer_ +
            *beta_t_ * *eta_t_ / (*x_t_) * (*damping_energy_loss_ - *gamma_t_ * *passivity_observer_);

        // 8. update x_t
        *x_t_ += (*x_t_dot_ * dt);

        // 9. update energy level
        *energy_level_ = 0.5 * (*x_t_) * (*x_t_);

        // 10. update alpha
        if (*energy_level_ >= *energy_lower_bound_ + *delta_energy_) {*alpha_t_ = 1.0;}
        else if (*energy_level_ >= *energy_lower_bound_ && *energy_level_ < *energy_lower_bound_ + *delta_energy_) {
            *alpha_t_ = 0.5 * (1-std::cos((*energy_level_ - *energy_lower_bound_) / *delta_energy_ * std::numbers::pi));
        }
        else *alpha_t_ = 0.0;

        // 11. update beta
        if (*energy_level_ < *energy_upper_bound_) *beta_t_ = 1.0;
        else *beta_t_ = 0.0;

        // 12 update coefficient
        {
            std::lock_guard lock(*mtx_);
            *wrench_coefficient_ = *lambda1_ * (*gamma_t_ + *alpha_t_ * (1 - *gamma_t_));
            *twist_coefficient_ = *lambda2_ * (*gamma_t_ + *alpha_t_ * (1 - *gamma_t_));
        }
    }

    /**
* @brief [Function for updating the state variables concerning energy tank and power port]
*
* @param[in]  x_d_dot: A 6-element vector: the desired End-Effector velocity sent to the cartesian impedance controller for
* tracking. It represents the End-Effector pose in the robot link0 frame.
* @param[in]  F_d: A 6-element vector: the desired wrench applied from the robot End-Effector frame to the environment.
* The input needs to be reversed when it is the desired perceived wrench by the End-Effector and represented in the robot
* link0 frame (e.g. directly output by the dp policy).
* @param[in] x_dp_dot: A 6-element vector: the desired End-Effector velocity sent to the cartesian impedance controller
* for tracking. It represents the End-Effector velocity in the robot link0 frame.
* @param[in] F_ext: A 6-element vector: the perceived wrench at the robot End-Effector from the environment.
* @param[in] x_dot_cartesian_error: A 6-element vector: the velocity error of the cartesian impedance controller.
* @param[in] x_dot_admittance_error: A 6-element vector: the velocity difference of the admittance controller.
* @param[in] damp_c_pos A 3 * 3 matrix: the upper left corner of rhe
* damping matrix of the cartesian impedance controller
* @param[in] damp_c_rot A 3 * 3 matrix: the bottom right corner of the
* damping matrix of the cartesian impedance controller
* @param[in] damp_a A 6 * 6 matrix: the damping matrix of the admittance controller
* @param[in] reliability: A double float number between 0 and 1 indicating the reliability of the policy output compared
* to the data distribution which the model tries to fit.
* @return:
* @note: Ensure the frame of reference for all input parameters is robot link0 frame.
* @warning
*/
    void EnergyTank::update_state_variables(
        const Eigen::Matrix<double, 6, 1> &x_d_dot,
        const Eigen::Matrix<double, 6, 1> &F_d,
        const Eigen::Matrix<double, 6, 1> &x_dp_dot,
        const Eigen::Matrix<double, 6, 1> &F_ext,
        const Eigen::Matrix<double, 6, 1> &x_dot_cartesian_error,
        const Eigen::Matrix<double, 6, 1> &x_dot_admittance_error,
        const Eigen::Matrix<double, 3, 3>& damp_c_pos,
        const Eigen::Matrix<double, 3, 3>& damp_c_rot,
        const Eigen::Matrix<double, 6, 6>& damp_a,
        const double &reliability) const {
        assert(reliability > 0.0);

        // 1. calculate port power
        double const power_port1 = x_d_dot.transpose() * F_d;
        double const power_port2 = -x_dp_dot.transpose() * F_ext;
        double const power_port3 = -x_dp_dot.transpose() * F_d;

        {
            std::lock_guard lock(*mtx_);
            *power_port1_ = power_port1;
            *power_port2_ = power_port2;
            *power_port3_ = power_port3;
        }


        // 2. update lambda
        {
            std::lock_guard lock(*mtx_);
            if (power_port1 > *power_port1_max_) {*lambda1_ = *power_port1_max_ / power_port1;}
            else *lambda1_ = 1.0;
            if (power_port2 > *power_port2_max_) {*lambda2_ = *power_port2_max_ / power_port2;}
            else *lambda2_ = 1.0;
            if (power_port3 > *power_port3_max_) {*lambda3_ = *power_port3_max_ / power_port3;}
            else *lambda3_ = 1.0;

            if (*lambda3_ == 1.0) {
                // 三个端口功率都正常
                if (*lambda1_ == 1.0 && *lambda2_ == 1.0) {
                }
                // 端口1或端口2超额:此时端口三被迫降低功率，
                else if (*lambda1_ != 1.0 || *lambda2_ != 1.0) {
                    *lambda3_ = *lambda1_ * *lambda2_;
                }
            }
            else {
                // 只有端口3不正常，此时选择调节x_dp_dot
                if (*lambda1_ == 1.0 && *lambda2_ == 1.0) {
                    *lambda2_ = *lambda3_;
                }
                // 三个端口都不正常，或者端口1/2与端口3不正常：
                // 此时需要比较端口12的系数乘积与端口3的大小，若小则端口三被动完成调整，否则取其中最小的
                else if (*lambda1_ != 1.0 || *lambda2_ != 1.0) {
                    if (*lambda1_ * *lambda2_ <= *lambda3_) {
                        *lambda3_ = *lambda1_ * *lambda2_;
                    }
                    else {
                        if (*lambda2_ != 1.0) {
                            *lambda2_ = *lambda3_ / *lambda1_;
                        }
                        else {
                            *lambda1_ = *lambda3_;
                        }
                    }
                }
            }
        }

        // 3. update Ppo
        *passivity_observer_ = *lambda1_ * power_port1 + *lambda2_ * power_port2 + *lambda3_ * power_port3;

        // 4. update gamma
        if (*passivity_observer_ > 0.0) {*gamma_t_ = 0.0;}
        else *gamma_t_ = 1.0;

        // 5. update eta
        *eta_t_ = std::clamp(1.0 / (1.0 + exp(-*k_ * (reliability - 0.5))), 0.0, 1.0);

        // 6. calculate damping attrition
        *damping_energy_loss_ =
            (x_dot_cartesian_error.head(3).transpose() * (damp_c_pos) * x_dot_cartesian_error.head(3) +
            x_dot_cartesian_error.tail(3).transpose() * (damp_c_rot) * x_dot_cartesian_error.tail(3) +
            x_dot_admittance_error.transpose() * (damp_a) * x_dot_admittance_error).value();

        // 7. calculate x_t_dot
        *x_t_dot_ = 1.0 / (*x_t_) * *alpha_t_ * (*gamma_t_ - 1) * *passivity_observer_ +
            *beta_t_ * *eta_t_ / (*x_t_) * (*damping_energy_loss_ - *gamma_t_ * *passivity_observer_);

        // 8. update x_t
        *x_t_ += (*x_t_dot_ * dt);

        // 9. update energy level
        *energy_level_ = 0.5 * (*x_t_) * (*x_t_);

        // 10. update alpha
        if (*energy_level_ >= *energy_lower_bound_ + *delta_energy_) {*alpha_t_ = 1.0;}
        else if (*energy_level_ >= *energy_lower_bound_ && *energy_level_ < *energy_lower_bound_ + *delta_energy_) {
            *alpha_t_ = 0.5 * (1-std::cos((*energy_level_ - *energy_lower_bound_) / *delta_energy_ * std::numbers::pi));
        }
        else *alpha_t_ = 0.0;

        // 11. update beta
        if (*energy_level_ < *energy_upper_bound_) *beta_t_ = 1.0;
        else *beta_t_ = 0.0;

        // 12 update coefficient
        *wrench_coefficient_ = *lambda1_ * (*gamma_t_ + *alpha_t_ * (1 - *gamma_t_));
        *twist_coefficient_ = *lambda2_ * (*gamma_t_ + *alpha_t_ * (1 - *gamma_t_));
    }

    bool EnergyTank::get_wrench_coefficient(double &wrench_coefficient) const {
        if (wrench_coefficient_ != nullptr) {
            std::lock_guard<std::mutex> lock(*mtx_);
            wrench_coefficient = *wrench_coefficient_;
            return true;
        }
        return false;
    }

    bool EnergyTank::get_twist_coefficient(double &twist_coefficient) const {
        if(twist_coefficient_ != nullptr) {
            std::lock_guard<std::mutex> lock(*mtx_);
            twist_coefficient = *twist_coefficient_;
            return true;
        }
        return false;
    }

    void EnergyTank::get_coefficient_msg(Vector3 &msg) const {
        std::lock_guard<std::mutex> lock(*mtx_);
        msg.x = *wrench_coefficient_;
        msg.y = *twist_coefficient_;
        msg.z = (*energy_level_ - *energy_lower_bound_) / (*energy_upper_bound_ - *energy_lower_bound_);
    }

    void EnergyTank::get_lambda_msg(Vector3 &msg) const {
        std::lock_guard<std::mutex> lock(*mtx_);
        msg.x = *lambda1_;
        msg.y = *lambda2_;
        msg.z = *lambda3_;
    }

    void EnergyTank::get_port_power_msg(Vector3 &msg) const {
        std::lock_guard<std::mutex> lock(*mtx_);
        msg.x = *power_port1_;
        msg.y = *power_port2_;
        msg.z = *power_port3_;
    }

    void EnergyTank::reset() const {
        *energy_level_ = *energy_upper_bound_;
        // Initialize x_t and x_t_dot
        *x_t_ = std::sqrt(*energy_level_ * 2);
        *x_t_dot_ = 0.0;

        //Initialize alpha, beta, gamma, lambda and power_port
        *alpha_t_ = 1.0;
        *beta_t_ = 0.0;
        *gamma_t_ = 0.0;
        *eta_t_ = 0.0;
        *lambda1_ = 0.0;
        *lambda2_ = 0.0;
        *lambda3_ = 0.0;
        *power_port1_ = 0.0;
        *power_port2_ = 0.0;
        *power_port3_ = 0.0;

        // Passivity Observer
        *passivity_observer_ = 0.0;

        // Damping loss
        *damping_energy_loss_ = 0.0;

        // Coefficients of the desired wrench for admittance controller and twist for cartesian impedance controller
        *wrench_coefficient_ = 1.0;
        *twist_coefficient_ = 1.0;
    }
}
