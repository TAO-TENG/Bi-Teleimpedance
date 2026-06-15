/*
* @file: admittance_controller.cpp
 * @author: Delson
 * @date: 6/17/25
 * @brief: admittance controller.
 */

#include "minder1_franka_interface/admittance_controller.h"
namespace minder1_franka_interface {
AdmittanceController::AdmittanceController(
    const std::array<double, 6> &mass,
    const std::array<double, 6> &damping,
    const std::array<double, 6> &K,
    const rclcpp::Logger &logger): logger_(logger) {
    // Initialization
    has_start_state_ = std::make_shared<bool>(false);
    pos_mass_ = std::make_shared<Eigen::Vector3d>();
    pos_damping_ = std::make_shared<Eigen::Vector3d>();
    pos_K_ = std::make_shared<Eigen::Vector3d>();
    rot_mass_ = std::make_shared<Eigen::Vector3d>();
    rot_damping_ = std::make_shared<Eigen::Vector3d>();
    rot_K_ = std::make_shared<Eigen::Vector3d>();
    external_force_ = std::make_shared<Eigen::Vector3d>();
    external_torque_ = std::make_shared<Eigen::Vector3d>();
    desired_force_ = std::make_shared<Eigen::Vector3d>();
    desired_torque_ = std::make_shared<Eigen::Vector3d>();
    xa_pos_ = std::make_shared<Eigen::Vector3d>();
    xa_dot_pos_ = std::make_shared<Eigen::Vector3d>();
    xa_ddot_pos_ = std::make_shared<Eigen::Vector3d>();
    xa_rot_ = std::make_shared<Eigen::Vector3d>();
    xa_dot_rot_ = std::make_shared<Eigen::Vector3d>();
    xa_ddot_rot_ = std::make_shared<Eigen::Vector3d>();
    // Initialize admittance model parameters
    Eigen::Matrix<double, 6, 1> mass_vector = Eigen::Map<const Eigen::Matrix<double, 6, 1>>(mass.data());
    Eigen::Matrix<double, 6, 1> damping_vector = Eigen::Map<const Eigen::Matrix<double, 6, 1>>(damping.data());
    Eigen::Matrix<double, 6, 1> K_vector = Eigen::Map<const Eigen::Matrix<double, 6, 1>>(K.data());
    *pos_mass_ = mass_vector.head(3);
    *rot_mass_ = mass_vector.tail(3);
    *pos_damping_ = damping_vector.head(3);
    *rot_damping_ = damping_vector.tail(3);
    *pos_K_ = K_vector.head(3);
    *rot_K_ = K_vector.tail(3);
    // set start state
    xa_pos_->setZero();
    xa_dot_pos_->setZero();
    xa_ddot_pos_->setZero();
    xa_rot_->setZero();
    xa_dot_rot_->setZero();
    xa_ddot_rot_->setZero();
    RCLCPP_INFO(logger_, "The admittance controller has been successfully initialized.");
}

// ---Admittance controller close-loop update process--- //
// All the forces and torques must be transformed to the link0 frame of the robot before sending to this function
bool AdmittanceController::update(
    const Eigen::Vector3d &desired_force,
    const Eigen::Vector3d &desired_torque,
    const Eigen::Vector3d &external_force,
    const Eigen::Vector3d &external_torque) const {
    Eigen::Vector3d const force_error = external_force - desired_force;
    Eigen::Vector3d const torque_error = external_torque - desired_torque;
    if (calculate_translate_(force_error) && calculate_rotate_(torque_error)) {
        return true;
    }
    RCLCPP_WARN_ONCE(logger_, "Admittance controller update failed.");
    return false;
}

bool AdmittanceController::update(
    const Eigen::Vector3d &desired_force,
    const Eigen::Vector3d &desired_torque,
    const Eigen::Vector3d &external_force,
    const Eigen::Vector3d &external_torque,
    const Eigen::Vector3d &reference_pos,
    const Eigen::Quaterniond &reference_quat,
    AdmittanceControllerOutput &output) const {
    Eigen::Quaterniond const reference_quat_norm = reference_quat.normalized();
    Eigen::Vector3d const force_error = external_force - desired_force;
    Eigen::Vector3d const torque_error = external_torque - desired_torque;
    if (calculate_translate_(force_error) && calculate_rotate_(torque_error)) {
        output.xa_pos = reference_pos + (*xa_pos_);
        double const theta_xa_rot = xa_rot_->norm();
        if (theta_xa_rot < 1e-6) {
            output.xa_quat = reference_quat_norm;
        }
        else {
            Eigen::Vector3d const axis = xa_rot_->normalized();
            Eigen::AngleAxisd const xa_angle_axis = Eigen::AngleAxisd(theta_xa_rot, axis);
            Eigen::Matrix3d const xa_rotation_matrix = xa_angle_axis.toRotationMatrix();
            Eigen::Matrix3d const reference_rotation_matrix = reference_quat_norm.toRotationMatrix();
            Eigen::Matrix3d const updated_rotation_matrix = xa_rotation_matrix * reference_rotation_matrix;
            output.xa_quat = Eigen::Quaterniond(updated_rotation_matrix);
            output.xa_quat.normalize();
        }
        return true;
    }
    RCLCPP_WARN_ONCE(logger_, "Admittance controller update failed.");
    return false;
}

bool AdmittanceController::update(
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
    AdmittanceControllerOutput &output) const {
    Eigen::Quaterniond const reference_quat_norm = reference_quat.normalized();
    Eigen::Vector3d const force_error = external_force - desired_force;
    Eigen::Vector3d const torque_error = external_torque - desired_torque;
    if (calculate_translate_(force_error) && calculate_rotate_(torque_error)) {
        output.xa_pos = reference_pos + (*xa_pos_);
        output.xa_dot_pos = reference_dot_pos + (*xa_dot_pos_);
        output.xa_ddot_pos = reference_ddot_pos + (*xa_ddot_pos_);
        double const theta_xa_rot = xa_rot_->norm();
        if (theta_xa_rot < 1e-6) {
            output.xa_quat = reference_quat_norm;
            output.xa_dot_rot = reference_dot_rot;
            output.xa_ddot_rot = reference_ddot_rot;
        }
        else {
            Eigen::Vector3d const axis = xa_rot_->normalized();
            Eigen::AngleAxisd const xa_angle_axis = Eigen::AngleAxisd(theta_xa_rot, axis);
            Eigen::Matrix3d const xa_rotation_matrix = xa_angle_axis.toRotationMatrix();
            Eigen::Matrix3d const reference_rotation_matrix = reference_quat_norm.toRotationMatrix();
            Eigen::Matrix3d const updated_rotation_matrix = xa_rotation_matrix * reference_rotation_matrix;
            output.xa_quat = Eigen::Quaterniond(updated_rotation_matrix);
            output.xa_quat.normalize();
            output.xa_dot_rot = reference_dot_rot + (*xa_dot_rot_);
            output.xa_ddot_rot = reference_ddot_rot + (*xa_ddot_rot_);
        }
    return true;
}
RCLCPP_WARN_ONCE(logger_, "Admittance controller update failed.");
return false;
}

bool AdmittanceController::calculate_translate_(const Eigen::Vector3d &force_error) const{
    if (*has_start_state_) {
        Eigen::Vector3d xa_acc =
            (force_error - pos_damping_->cwiseProduct(*xa_dot_pos_) -
                pos_K_->cwiseProduct(*xa_pos_)).cwiseQuotient(*pos_mass_);
        Eigen::Vector3d xa_dot = *xa_dot_pos_ + xa_acc * dt;
        Eigen::Vector3d xa = *xa_pos_ + xa_dot * dt;
        *xa_ddot_pos_ = xa_acc;
        *xa_dot_pos_ = xa_dot;
        *xa_pos_ = xa;
        return true;
    }
    return false;
}

bool AdmittanceController::calculate_rotate_(const Eigen::Vector3d &torque_error) const {
    if (*has_start_state_) {
        Eigen::Vector3d xa_acc =
            (torque_error - rot_damping_->cwiseProduct(*xa_dot_rot_) -
                rot_K_->cwiseProduct(*xa_rot_)).cwiseQuotient(*rot_mass_);
        Eigen::Vector3d xa_dot = *xa_dot_rot_ + xa_acc * dt;
        // ---Update xa_rot by applying the rotation matrix multiplication rule--- //
        Eigen::Matrix3d xa_rotation;
        Eigen::Matrix3d xa_delta_rotation;
        // Calculate the rotation matrix from xa_rot
        if (xa_rot_->norm() < 1e-6) {
            xa_rotation  = Eigen::Matrix3d::Identity();
        }
        else {
            double theta_a = xa_rot_->norm();
            Eigen::Vector3d axis_a = xa_rot_->normalized();
            Eigen::AngleAxisd xa_angle_axis(theta_a, axis_a);
            xa_rotation = xa_angle_axis.toRotationMatrix();
        }
        // Calculate the rotation matrix from xa_dot * dt
        if ((xa_dot * dt).norm() < 1e-6) {
            xa_delta_rotation = Eigen::Matrix3d::Identity();
        }
        else {
            double theta_delta = (xa_dot * dt).norm();
            Eigen::Vector3d axis_delta = (xa_dot * dt).normalized();
            Eigen::AngleAxisd xa_delta_angle_axis(theta_delta, axis_delta);
            xa_delta_rotation = xa_delta_angle_axis.toRotationMatrix();
        }
        // Calculate the updated xa_rotation_matrix
        Eigen::Matrix3d xa_rot = xa_delta_rotation * xa_rotation;
        Eigen::AngleAxisd xa_rot_angle_axis(xa_rot);
        Eigen::Vector3d xa = xa_rot_angle_axis.angle() * xa_rot_angle_axis.axis();

        *xa_ddot_rot_ = xa_acc;
        *xa_dot_rot_ = xa_dot;
        *xa_rot_ = xa;
        return true;
    }
    else return false;
}

bool AdmittanceController::getstate(AdmittanceState &admittance_state) const {
    if (*has_start_state_) {
        admittance_state.xa_pos = *xa_pos_;
        admittance_state.xa_dot_pos = *xa_dot_pos_;
        admittance_state.xa_ddot_pos = *xa_ddot_pos_;
        admittance_state.xa_rot = *xa_rot_;
        admittance_state.xa_dot_rot = *xa_dot_rot_;
        admittance_state.xa_ddot_rot = *xa_ddot_rot_;
        return true;
    }
    return false;
}

/**
* @brief [Function for initialize the admittance model start point]
*
* @param[in]  real_pose: A 6-element vector: the first three represent robot's position in the base frame,
*                     and the last three represent its orientation in axis-angle form.
* @param[in]  reference_pose: A 6-element vector: the first three represent reference position in the base frame,
*                     and the last three represent reference orientation in axis-angle form.
* @param[in] real_twist: A 6-element vector: the first three represent real linear velocity in the base frame,
*                    and the last three represent real angular velocity.
* @param[in] reference_twist: A 6-element vector: the first three represent reference linear velocity in the base frame,
*                    and the last three represent reference angular velocity.
* @return:
* @retval:
*
* @note: Ensure the frame of reference for all input parameters is robot link0 (base) frame.
* @warning
*/
void AdmittanceController::setStartState(
    const Eigen::VectorXd &real_pose,
    const Eigen::VectorXd &reference_pose,
    const Eigen::VectorXd &real_twist,
    const Eigen::VectorXd &reference_twist
    ) const{
    //------------------------check input size---------------------------//
    if (real_pose.size() != 6 || reference_pose.size() != 6 || real_twist.size() != 6 || reference_twist.size() != 6) {
        throw std::invalid_argument("All input vectors must be 6-element Eigen::VectorXd.");
    }
    // Compute position error
    Eigen::VectorXd pos_error = real_pose.head(3) - reference_pose.head(3);
    pos_error = pos_error.unaryExpr([](double x) { return (abs(x) < 1e-4) ? 0. : x; });
    // Compute orientation error
    double theta_real;
    double theta_ref;
    Eigen::Vector3d axis_real;
    Eigen::Vector3d axis_ref;
    Eigen::AngleAxisd real_angle_axis;
    Eigen::AngleAxisd ref_angle_axis;
    Eigen::Matrix3d real_rotation = Eigen::Matrix3d::Identity();
    Eigen::Matrix3d ref_rotation = Eigen::Matrix3d::Identity();
    Eigen::Vector3d rot_error = Eigen::Vector3d::Zero();
    //Angle*Unit-Axis -> AngleAxis -> Rotation Matrix-> Rotation Error -> AngleAxis Error//
    theta_real = real_pose.tail(3).norm();
    theta_ref = reference_pose.tail(3).norm();
    if (theta_real > 1e-6) {
        axis_real = real_pose.tail(3).normalized();
        real_angle_axis = Eigen::AngleAxisd(theta_real, axis_real);
        real_rotation = real_angle_axis.toRotationMatrix();
    }
    if (theta_ref > 1e-6) {
        axis_ref = reference_pose.tail(3).normalized();
        ref_angle_axis = Eigen::AngleAxisd(theta_ref, axis_ref);
        ref_rotation = ref_angle_axis.toRotationMatrix();
    }
    Eigen::Matrix3d rot_error_rotation = real_rotation * ref_rotation.inverse();
    Eigen::AngleAxisd rot_error_angle_axis(rot_error_rotation);
    if (rot_error_angle_axis.angle() > 1e-6) {
        rot_error = rot_error_angle_axis.angle() * rot_error_angle_axis.axis();
    }
    // Compute twist error
    Eigen::VectorXd twist_error = real_twist - reference_twist;

    if (!xa_pos_ || !xa_dot_pos_ || !xa_ddot_pos_ || !xa_rot_ || !xa_dot_rot_ || !xa_ddot_rot_ || !has_start_state_) {
        RCLCPP_ERROR(logger_,"Class member pointers in admittance controller are not initialized.");
        throw std::runtime_error("Pointer is null!");
    }

    *xa_pos_ = pos_error;
    *xa_dot_pos_ = twist_error.head(3);
    xa_ddot_pos_->setZero();
    *xa_rot_ = rot_error;
    *xa_dot_rot_ = twist_error.tail(3);
    xa_ddot_rot_->setZero();
    *has_start_state_ = true;
    RCLCPP_INFO(logger_, "Admittance controller start state set.");
    RCLCPP_INFO(logger_, "Position error: [%.3f, %.3f, %.3f], Orientation error: [%.3f, %.3f, %.3f]",
                pos_error(0), pos_error(1), pos_error(2),
                rot_error(0), rot_error(1), rot_error(2));
}

/**
* @brief [Function for initialize the admittance model start point]
*
* @param[in]  reference_pos: A 3-element vector: 3 elements [x, y ,z] represent reference position in the base frame.
* @param[in]  reference_q: An Eigen::Quaterniond vector: 4 elements [w, x, y ,z] represent reference orientation
*                     in the base frame.
* @param[in]  real_pos: A 3-element vector: 3 elements [x, y ,z] represent real position in the base frame.
* @param[in]  real_q: An Eigen::Quaterniond vector: 4 elements [w, x, y ,z] represent real orientation
*                     in the base frame.
* @param[in]  real_twist: A 6-element vector: the first three represent real linear velocity in the base frame,
*                     and the last three represent real angular velocity.
* @param[in]  reference_twist: A 6-element vector: the first three represent real linear velocity in the base frame,
*                     and the last three represent real angular velocity.
* @return:
* @retval:
*
* @note: Ensure the frame of reference for all input parameters is robot link0 (base) frame.
* @warning
*/
void AdmittanceController::setStartState(
    const Eigen::Vector3d &reference_pos,
    const Eigen::Quaterniond &reference_q,
    const Eigen::Vector3d &real_pos,
    const Eigen::Quaterniond &real_q,
    const Eigen::VectorXd &real_twist,
    const Eigen::VectorXd &reference_twist
    ) const{
    //------------------------check input size---------------------------//
    if (real_twist.size() != 6 || reference_twist.size() != 6) {
        throw std::invalid_argument("Twist vectors must be 6-element Eigen::VectorXd.");
    }
    // Compute position error
    Eigen::Vector3d pos_error = real_pos - reference_pos;
    pos_error = pos_error.unaryExpr([](double x) { return (abs(x) < 1e-4) ? 0. : x; });
    // Normalize the quaternion
    Eigen::Quaterniond reference_q_norm = reference_q.normalized();
    Eigen::Quaterniond real_q_norm = real_q.normalized();
    if (reference_q_norm.coeffs().dot(real_q_norm.coeffs()) < 0.0) {
        reference_q_norm.coeffs() = -reference_q_norm.coeffs();
    }
    // Compute orientation error
    Eigen::Quaterniond delta_q = real_q_norm * reference_q_norm.conjugate();
    Eigen::AngleAxisd delta_angle_axis(delta_q.normalized());
    Eigen::Vector3d rot_error = Eigen::Vector3d::Zero();
    if (delta_angle_axis.angle() > 1e-6) {
       rot_error = delta_angle_axis.angle() * delta_angle_axis.axis();
    }
    // Compute twist error
    Eigen::VectorXd twist_error = real_twist - reference_twist;

    if (!xa_pos_ || !xa_dot_pos_ || !xa_ddot_pos_ || !xa_rot_ || !xa_dot_rot_ || !xa_ddot_rot_ || !has_start_state_) {
        RCLCPP_ERROR(logger_,"Class member pointers in admittance controller are not initialized.");
        throw std::runtime_error("Pointer is null!");
    }

    *xa_pos_ = pos_error;
    *xa_dot_pos_ = twist_error.head(3);
    xa_ddot_pos_->setZero();
    *xa_rot_ = rot_error;
    *xa_dot_rot_ = twist_error.tail(3);
    xa_ddot_rot_->setZero();

    *has_start_state_ = true;
    RCLCPP_INFO(logger_, "Admittance controller start state set.");
    RCLCPP_INFO(logger_, "Position error: [%.3f, %.3f, %.3f], Orientation error: [%.3f, %.3f, %.3f]",
                pos_error(0), pos_error(1), pos_error(2),
                rot_error(0), rot_error(1), rot_error(2));
}

void AdmittanceController::reset() {
    xa_pos_->setZero();
    xa_dot_pos_->setZero();
    xa_ddot_pos_->setZero();
    xa_rot_->setZero();
    xa_dot_rot_->setZero();
    xa_ddot_rot_->setZero();
    *has_start_state_ = false;
    RCLCPP_INFO(logger_, "Admittance controller has been reset.");
}

bool AdmittanceController::is_ready() const {
    return (*has_start_state_);
}

void AdmittanceController::reset_parameter(
        const std::array<double, 6> &mass,
        const std::array<double, 6> &damping,
        const std::array<double, 6> &k) {
    Eigen::Matrix<double, 6, 1> mass_vector = Eigen::Map<const Eigen::Matrix<double, 6, 1>>(mass.data());
    Eigen::Matrix<double, 6, 1> damping_vector = Eigen::Map<const Eigen::Matrix<double, 6, 1>>(damping.data());
    Eigen::Matrix<double, 6, 1> K_vector = Eigen::Map<const Eigen::Matrix<double, 6, 1>>(k.data());
    *pos_mass_ = mass_vector.head(3);
    *rot_mass_ = mass_vector.tail(3);
    *pos_damping_ = damping_vector.head(3);
    *rot_damping_ = damping_vector.tail(3);
    *pos_K_ = K_vector.head(3);
    *rot_K_ = K_vector.tail(3);
}

void AdmittanceController::get_parameter(
        std::array<double, 6> &mass,
        std::array<double, 6> &damping,
        std::array<double, 6> &k) {
    mass[0] = (*pos_mass_)[0];
    mass[1] = (*pos_mass_)[1];
    mass[2] = (*pos_mass_)[2];
    mass[3] = (*rot_mass_)[0];
    mass[4] = (*rot_mass_)[1];
    mass[5] = (*rot_mass_)[2];
    damping[0] = (*pos_damping_)[0];
    damping[1] = (*pos_damping_)[1];
    damping[2] = (*pos_damping_)[2];
    damping[3] = (*rot_damping_)[0];
    damping[4] = (*rot_damping_)[1];
    damping[5] = (*rot_damping_)[2];
    k[0] = (*pos_K_)[0];
    k[1] = (*pos_K_)[1];
    k[2] = (*pos_K_)[2];
    k[3] = (*rot_K_)[0];
    k[4] = (*rot_K_)[1];
    k[5] = (*rot_K_)[2];
}

Eigen::Matrix<double, 6, 6> AdmittanceController::get_mass_matrix() const {
    Eigen::Matrix<double, 6, 6> mass_matrix = Eigen::Matrix<double, 6, 6>::Identity();
    mass_matrix.topLeftCorner(3, 3) = pos_mass_->asDiagonal();
    mass_matrix.bottomRightCorner(3, 3) = rot_mass_->asDiagonal();
    return mass_matrix;
}

Eigen::Matrix<double, 6, 6> AdmittanceController::get_damping_matrix() const {
    Eigen::Matrix<double, 6, 6> damping_matrix = Eigen::Matrix<double, 6, 6>::Identity();
    damping_matrix.topLeftCorner(3, 3) = pos_damping_->asDiagonal();
    damping_matrix.bottomRightCorner(3, 3) = rot_damping_->asDiagonal();
    return damping_matrix;
}

Eigen::Matrix<double, 6, 6> AdmittanceController::get_stiffness_matrix() const {
    Eigen::Matrix<double, 6, 6> stiffness_matrix = Eigen::Matrix<double, 6, 6>::Identity();
    stiffness_matrix.topLeftCorner(3, 3) = pos_K_->asDiagonal();
    stiffness_matrix.bottomRightCorner(3, 3) = rot_K_->asDiagonal();
    return stiffness_matrix;
}
}

