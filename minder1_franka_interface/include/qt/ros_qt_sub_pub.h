// control_node.hpp
#pragma once

#include <iostream>
#include <vector>
#include <thread>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <eigen3/Eigen/Dense>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "experiment/experiment_manager.hpp"

class ControlNode {
private:
    bool next_point_;
    Eigen::Matrix<double, 7, 1>* shared_matrix_;

    // ========== 新增：位置误差相关 ==========
    double position_error_x_;       // X方向位置误差 (m)
    double position_error_y_;       // Y方向位置误差 (m)
    double position_error_z_;       // Z方向位置误差 (m)
    std::mutex position_error_mutex_;  // 保护位置误差数据的互斥锁

public:
    bool control_active_;
    bool external_control_active_;
    bool varibale_impedance_active_;
    int mode;

    ControlNode(rclcpp::Node::SharedPtr node, std::string nodeName,
                Eigen::Matrix<double, 7, 1>* external_matrix, double update_rate = 10)
        : node_(node), control_active_(false), shared_matrix_(external_matrix),
          position_error_x_(0.0), position_error_y_(0.0), position_error_z_(0.0) {

        experimentManager_ = std::make_shared<ExperimentManager>();

        matrix_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "torque_command", 10);

        // 实验状态发布者
        experiment_status_pub_ = node_->create_publisher<std_msgs::msg::String>(
            "experiment_status", 10);

        // ========== 新增：位置误差发布者 ==========
        // 话题名会自动加上节点命名空间，如 /fr3_left/position_error
        position_error_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>(
            "position_error", 10);

        // 初始化订阅者
        control_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/control_start", 10,
            std::bind(&ControlNode::controlStartCallback, this, std::placeholders::_1));

        // 实验命令订阅者
        experiment_cmd_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/experiment_command", 10,
            std::bind(&ControlNode::experimentCommandCallback, this, std::placeholders::_1));

        // 初始化定时器（但不启动）
        timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
            std::bind(&ControlNode::timerCallback, this));
        timer_->cancel();

        // 状态发布定时器
        status_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
            std::bind(&ControlNode::statusTimerCallback, this));
        status_timer_->cancel();

        // ========== 新增：位置误差发布定时器 ==========
        // 50Hz 发布位置误差（可根据需要调整）
        position_error_timer_ = node_->create_wall_timer(
            std::chrono::milliseconds(20),  // 50Hz
            std::bind(&ControlNode::positionErrorTimerCallback, this));
        position_error_timer_->cancel();  // 初始不激活

        control_active_ = false;
        next_point_ = false;
        external_control_active_ = false;
        varibale_impedance_active_ = false;
        mode = 0;

        RCLCPP_INFO(node_->get_logger(), "ControlNode initialized.");
        RCLCPP_INFO(node_->get_logger(), "Position error topic: %s/position_error",
                    node_->get_namespace());
    }

    // 启动定时器（开始发布）
    void startPublishing() {
        timer_->reset();
        status_timer_->reset();
        position_error_timer_->reset();  // 新增：启动位置误差发布
        RCLCPP_INFO(node_->get_logger(), "Publishing started (including position error).");
    }

    // 停止定时器（停止发布）
    void stopPublishing() {
        timer_->cancel();
        status_timer_->cancel();
        position_error_timer_->cancel();  // 新增：停止位置误差发布
        RCLCPP_INFO(node_->get_logger(), "Publishing stopped.");
    }

    bool get_next_point_flag() {
        auto ret = next_point_;
        next_point_ = false;
        return ret;
    }

    // ========== 新增：位置误差设置接口 ==========

    void setPositionError(const Eigen::Vector3d& error) {
        std::lock_guard<std::mutex> lock(position_error_mutex_);
        position_error_x_ = error(0);
        position_error_y_ = error(1);
        position_error_z_ = error(2);
    }

    /**
     * @brief 获取当前位置误差
     * @return 位置误差向量 [x, y, z]
     */
    Eigen::Vector3d getPositionError() const {
        std::lock_guard<std::mutex> lock(const_cast<std::mutex&>(position_error_mutex_));
        return Eigen::Vector3d(position_error_x_, position_error_y_, position_error_z_);
    }

    /**
     * @brief 立即发布位置误差（不等待定时器）
     */
    void publishPositionErrorNow() {
        positionErrorTimerCallback();
    }

    // ========== 实验管理接口 ==========

    std::shared_ptr<ExperimentManager> getExperimentManager() {
        return experimentManager_;
    }

    void registerBicepsCurlExperiment(std::shared_ptr<BicepsCurlExperimentController> controller) {
        experimentManager_->registerBicepsCurl(controller);
        RCLCPP_INFO(node_->get_logger(), "BicepsCurl experiment registered.");
    }

    std::shared_ptr<BicepsCurlRosInterface> getBicepsCurlInterface() {
        return experimentManager_->getBicepsCurlInterface();
    }

    bool hasEmergencyStopRequest() {
        return experimentManager_->hasEmergencyStopRequest();
    }

private:
    void controlStartCallback(const std_msgs::msg::String::SharedPtr msg) {
        std::cout << msg->data << std::endl;
        if (msg->data == "start_robot_control") {
            control_active_ = true;
        } else if (msg->data == "next_waypoint") {
            next_point_ = true;
        } else if (msg->data == "start_external_control") {
            external_control_active_ = true;
        } else if (msg->data == "start_variable_impedance") {
            if (this->mode > 0) {
                varibale_impedance_active_ = true;
            }
        }
        RCLCPP_INFO(node_->get_logger(), "Received message: %s", msg->data.c_str());
    }

    void experimentCommandCallback(const std_msgs::msg::String::SharedPtr msg) {
        RCLCPP_INFO(node_->get_logger(), "Received experiment command: %s", msg->data.c_str());

        bool success = experimentManager_->handleCommand(msg->data);

        if (success) {
            RCLCPP_INFO(node_->get_logger(), "Experiment command executed: %s", msg->data.c_str());
        } else {
            RCLCPP_WARN(node_->get_logger(), "Failed to execute experiment command: %s",
                        msg->data.c_str());

            auto interface = experimentManager_->getBicepsCurlInterface();
            if (interface) {
                std_msgs::msg::String statusMsg;
                statusMsg.data = "ERROR: " + interface->getStatusMessage();
                experiment_status_pub_->publish(statusMsg);
            }
        }
    }

    void timerCallback() {
        if (matrix_pub_->get_subscription_count() == 0) {
            return;
        }

        std_msgs::msg::Float64MultiArray msg;
        for (int i = 0; i < shared_matrix_->rows(); ++i) {
            msg.data.push_back((*shared_matrix_)(i, 0));
        }
        matrix_pub_->publish(msg);
    }

    void statusTimerCallback() {
        if (experiment_status_pub_->get_subscription_count() == 0) {
            return;
        }

        auto statuses = experimentManager_->getAllStatus();
        for (const auto& status : statuses) {
            std_msgs::msg::String msg;
            msg.data = status.toJsonString();
            experiment_status_pub_->publish(msg);
        }

        if (statuses.empty()) {
            auto interface = experimentManager_->getBicepsCurlInterface();
            if (interface) {
                auto status = interface->getStatus();
                std_msgs::msg::String msg;
                msg.data = status.toJsonString();
                experiment_status_pub_->publish(msg);
            }
        }
    }

    // ========== 新增：位置误差发布回调 ==========
    void positionErrorTimerCallback() {
        // 即使没有订阅者也发布（可选：加上订阅者检查）
        // if (position_error_pub_->get_subscription_count() == 0) {
        //     return;
        // }

        std_msgs::msg::Float64MultiArray msg;

        {
            std::lock_guard<std::mutex> lock(position_error_mutex_);
            msg.data.push_back(position_error_x_);
            msg.data.push_back(position_error_z_);
            // 如果需要3D误差，取消下面的注释
            // msg.data.push_back(position_error_z_);
        }

        position_error_pub_->publish(msg);
    }

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr matrix_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

    // 实验相关
    std::shared_ptr<ExperimentManager> experimentManager_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experiment_cmd_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr experiment_status_pub_;
    rclcpp::TimerBase::SharedPtr status_timer_;

    // ========== 新增：位置误差发布器和定时器 ==========
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_error_pub_;
    rclcpp::TimerBase::SharedPtr position_error_timer_;
};