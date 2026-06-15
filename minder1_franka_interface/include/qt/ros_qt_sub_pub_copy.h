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
public:

    bool control_active_;
    bool external_control_active_;
    bool varibale_impedance_active_;
    int mode;

    ControlNode(rclcpp::Node::SharedPtr node, std::string nodeName, Eigen::Matrix<double, 7, 1>* external_matrix, double update_rate = 10)
        : node_(node), control_active_(false), shared_matrix_(external_matrix) {

      experimentManager_ = std::make_shared<ExperimentManager>();

      matrix_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("torque_command", 10);

      // 实验状态发布者
      experiment_status_pub_ = node_->create_publisher<std_msgs::msg::String>(
          "experiment_status", 10);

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
        timer_->cancel();  // 初始不激活


      // ========== 新增：状态发布定时器 ==========
      // 每 100ms 发布一次实验状态（10Hz）
      status_timer_ = node_->create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / update_rate)),
          std::bind(&ControlNode::statusTimerCallback, this));
      status_timer_->cancel();  // 初始不激活

        control_active_ = false;
        next_point_ = false;
        external_control_active_ = false;
        varibale_impedance_active_ = false;
        mode = 0;
        RCLCPP_INFO(node_->get_logger(), "ControlNode initialized.");
    }

    // 启动定时器（开始发布）
    void startPublishing() {
        timer_->reset();
        status_timer_->reset();
        RCLCPP_INFO(node_->get_logger(), "Publishing started.");
    }

    // 停止定时器（停止发布）
    void stopPublishing() {
        timer_->cancel();
        status_timer_->cancel();
        RCLCPP_INFO(node_->get_logger(), "Publishing stopped.");
    }

    bool get_next_point_flag() {
        auto ret = next_point_;
        next_point_ = false;
        return ret;
    }

  // ========== 新增：实验管理接口 ==========

  /**
   * @brief 获取实验管理器
   */
  std::shared_ptr<ExperimentManager> getExperimentManager() {
      return experimentManager_;
    }

  /**
   * @brief 注册 Biceps Curl 实验控制器
   */
  void registerBicepsCurlExperiment(std::shared_ptr<BicepsCurlExperimentController> controller) {
      experimentManager_->registerBicepsCurl(controller);
      RCLCPP_INFO(node_->get_logger(), "BicepsCurl experiment registered.");
    }

  /**
   * @brief 获取 Biceps Curl ROS 接口（便捷方法）
   */
  std::shared_ptr<BicepsCurlRosInterface> getBicepsCurlInterface() {
      return experimentManager_->getBicepsCurlInterface();
    }

  /**
   * @brief 检查是否有紧急停止请求
   */
  bool hasEmergencyStopRequest() {
      return experimentManager_->hasEmergencyStopRequest();
    }

private:
    // 回调函数：处理订阅的控制消息
    void controlStartCallback(const std_msgs::msg::String::SharedPtr msg) {
        std::cout << msg->data << std::endl;
        if (msg->data == "start_robot_control") {
            control_active_ = true;
        } else if (msg->data == "next_waypoint") {
            next_point_ = true;
        } else if (msg->data == "start_external_control") {
            external_control_active_ = true;
        }else if (msg->data == "start_variable_impedance") {
          if (this->mode > 0 ) {
            varibale_impedance_active_ = true;
          }
        }

        RCLCPP_INFO(node_->get_logger(), "Received message: %s", msg->data.c_str());
        // stopPublishing();
    }

  // 新增：实验命令回调
  void experimentCommandCallback(const std_msgs::msg::String::SharedPtr msg) {
      RCLCPP_INFO(node_->get_logger(), "Received experiment command: %s", msg->data.c_str());

      bool success = experimentManager_->handleCommand(msg->data);

      if (success) {
        RCLCPP_INFO(node_->get_logger(), "Experiment command executed: %s", msg->data.c_str());
      } else {
        RCLCPP_WARN(node_->get_logger(), "Failed to execute experiment command: %s",
                   msg->data.c_str());

        // 发布错误状态
        auto interface = experimentManager_->getBicepsCurlInterface();
        if (interface) {
          std_msgs::msg::String statusMsg;
          statusMsg.data = "ERROR: " + interface->getStatusMessage();
          experiment_status_pub_->publish(statusMsg);
        }
      }
    }

    // 定时器回调函数：更新矩阵并发布共享数据
    void timerCallback() {
        if (matrix_pub_->get_subscription_count() == 0) {
            return;
        }

        // 创建 ROS 消息
        std_msgs::msg::Float64MultiArray msg;

        // 填充数据（从共享指针中读取数据）
        for (int i = 0; i < shared_matrix_->rows(); ++i) {
            msg.data.push_back((*shared_matrix_)(i, 0));
        }

        // 发布消息
        matrix_pub_->publish(msg);
    }

  // 新增：状态发布回调
  void statusTimerCallback() {
      if (experiment_status_pub_->get_subscription_count() == 0) {
        return;
      }

      // 发布所有活跃实验的状态
      auto statuses = experimentManager_->getAllStatus();
      for (const auto& status : statuses) {
        std_msgs::msg::String msg;
        msg.data = status.toJsonString();  // 使用JSON格式便于解析
        experiment_status_pub_->publish(msg);
      }

      // 如果没有活跃实验但有接口，也发布状态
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

    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr matrix_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr control_sub_;
    rclcpp::TimerBase::SharedPtr timer_;

  // 新增：实验相关
  std::shared_ptr<ExperimentManager> experimentManager_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experiment_cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr experiment_status_pub_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};