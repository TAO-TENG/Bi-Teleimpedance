#pragma once
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <mutex>
#include <atomic>

class ArmSync {
public:
    ArmSync(rclcpp::Node* node, const std::string& self_name,
            const std::string& other_name) {
        pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/" + self_name + "/sync_param", 10);

        sub_ = node->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/" + other_name + "/sync_param", 10,
            [this](std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                // 用单独的锁只保护数据
                std::lock_guard<std::mutex> lk(data_mtx_);
                received_data_ = msg->data;
                received_ = true;
            });
    }

    void startSync(const std::vector<double>& my_param) {
        {
            std::lock_guard<std::mutex> lk(data_mtx_);
            received_ = false;
            received_data_.clear();
        }
        my_param_ = my_param;
        sending_ = true;
    }

    bool update() {
        if (!sending_) {
            return false;
        }
        
        // 先发布（不需要锁）
        std_msgs::msg::Float64MultiArray msg;
        msg.data = my_param_;
        pub_->publish(msg);

        // 检查是否收到（短暂加锁）
        bool got_it = false;
        {
            std::lock_guard<std::mutex> lk(data_mtx_);
            got_it = received_;
        }
        
        if (got_it) {
            sending_ = false;
            return true;
        }
        return false;
    }

    std::vector<double> getOtherParam() {
        std::lock_guard<std::mutex> lk(data_mtx_);
        return received_data_;
    }

    bool hasReceived() {
        std::lock_guard<std::mutex> lk(data_mtx_);
        return received_;
    }

    void reset() {
        sending_ = false;
        std::lock_guard<std::mutex> lk(data_mtx_);
        received_ = false;
        received_data_.clear();
    }

private:
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_;
    rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sub_;

    std::mutex data_mtx_;              // 只保护接收数据
    std::vector<double> my_param_;     // 只在主线程写，不需要锁
    std::vector<double> received_data_;
    std::atomic<bool> sending_{false}; // 用 atomic 避免锁
    bool received_ = false;
};