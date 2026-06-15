// experiment_controller_base.hpp
#pragma once

#include <rclcpp/rclcpp.hpp>
#include <Eigen/Dense>
#include <memory>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <franka/robot.h>

#include "imp/variable_imp.h"
#include "robot_kit/mpic_trajectory.h"
#include "robot_kit/key_detect.h"
#include "robot_kit/common_tools.h"
#include <franka_model/franka_bringup.h>
#include "biceps_curl/arm_sync.h"

// 前向声明 - 使用正确的类型
namespace minder1_franka_interface {
    class ImpedanceControlGenerator;
}

class ExperimentControllerBase : public std::enable_shared_from_this<ExperimentControllerBase> {
public:
    using Ptr = std::shared_ptr<ExperimentControllerBase>;

    virtual ~ExperimentControllerBase() = default;

    // ========== 生命周期函数 ==========
    virtual bool initialize(
        rclcpp::Node* node,
        Franka* arm,
        const std::string& arm_id,
        double ros_rate) = 0;

    virtual void update() = 0;
    virtual void shutdown() = 0;

    // ========== 查询接口 ==========
    virtual bool shouldContinue() const = 0;
    virtual Eigen::Matrix<double, 7, 1> getJointTorqueCommand() const = 0;
    virtual geometry_msgs::msg::PoseStamped getTcpPoseMsg() const = 0;
    virtual geometry_msgs::msg::WrenchStamped getTcpVelocityMsg() const = 0;
    virtual geometry_msgs::msg::WrenchStamped getTcpWrenchMsg() const = 0;
    virtual bool hasEmergencyStop() const { return false; }

    // ========== 外部组件注入接口 ==========
    virtual void setGenerator(minder1_franka_interface::ImpedanceControlGenerator* generator) {
        generator_ = generator;
    }

    virtual void setPublishers(
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub,
        rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr velocity_pub,
        rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr wrench_pub) {
        tcp_pose_publisher_ = pose_pub;
        tcp_velocity_publisher_ = velocity_pub;
        tcp_external_wrench_publisher_ = wrench_pub;
    }

protected:
    rclcpp::Node* node_ = nullptr;
    Franka* arm_ = nullptr;
    std::string arm_id_;
    double ros_rate_ = 1000.0;

    // 外部注入的组件 - 使用正确的类型
    minder1_franka_interface::ImpedanceControlGenerator* generator_ = nullptr;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tcp_pose_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr tcp_velocity_publisher_;
    rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr tcp_external_wrench_publisher_;
};