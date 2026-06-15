#ifndef KEY_DETECT_H
#define KEY_DETECT_H

// #include <iostream>
// #include <vector>
// #include <rclcpp/rclcpp.hpp>
// #include <termios.h>
// #include <unistd.h>
// #include <stdio.h>

// class KeyListener {
// public:
//     virtual void onKeyPress(int key) = 0; // 纯虚函数
// };
//
//
// class KeyManager {
// private:
//     std::vector<KeyListener*> listeners;
//     int keyValue;
//     std::mutex keyMutex;
//     bool updateKeyFlag = false;
//     std::atomic<bool> stopKeyManager = false;
// public:
//
//     KeyManager() {
//         scanKeyboard_run();
//     }
//
//     void addListener(KeyListener* listener) {
//         listeners.push_back(listener);
//     }
//
//     void notifyKeyPress(int key) {
//         for (KeyListener* listener : listeners) {
//             listener->onKeyPress(key); // 通知所有监听者
//         }
//     }
//
//     void scanKeyboard_run()
//     {
//         std::thread t1(&KeyManager::scanKeyboard, this);
//         t1.detach();
//     }
//
//     void stop()
//     {
//         stopKeyManager = true;
//     }
//
//     void scanKeyboard()
//     {
//         while(rclcpp::ok() && !stopKeyManager){
//             int key;
//             struct termios new_settings;
//             struct termios stored_settings;
//             tcgetattr(0,&stored_settings);
//             new_settings = stored_settings;
//             new_settings.c_lflag &= (~ICANON);
//             new_settings.c_cc[VTIME] = 0;
//             tcgetattr(0,&stored_settings);
//             new_settings.c_cc[VMIN] = 1;
//             tcsetattr(0,TCSANOW,&new_settings);
//             key = getchar();
//             tcsetattr(0,TCSANOW,&stored_settings);
//             keyMutex.lock();
//             keyValue = key;
//             updateKeyFlag = true;
//             keyMutex.unlock();
//             if (!stopKeyManager) {
//                 notifyKeyPress(key);
//             }
//           std::cout << "key " << key << std::endl;
//         }
//     }
//
// };



#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/int32.hpp>

class KeyListener {
public:
  virtual void onKeyPress(int key) = 0;
  virtual ~KeyListener() = default;
};

class KeyManager {
private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr key_sub_;
  std::vector<KeyListener*> listeners;

public:
  // 无参构造函数（保持兼容，但不会监听话题）
  KeyManager() = default;

  // 带节点的构造函数
  explicit KeyManager(rclcpp::Node::SharedPtr node) : node_(node) {
    key_sub_ = node_->create_subscription<std_msgs::msg::Int32>(
        "/key_input", 10,
        [this](const std_msgs::msg::Int32::SharedPtr msg) {
            notifyKeyPress(msg->data);
            RCLCPP_INFO(node_->get_logger(), "Received key: %d", msg->data);
        });
    RCLCPP_INFO(node_->get_logger(), "KeyManager initialized, listening on key_input");
  }

  void addListener(KeyListener* listener) {
    listeners.push_back(listener);
  }

  void notifyKeyPress(int key) {
    for (KeyListener* listener : listeners) {
      listener->onKeyPress(key);
    }
  }

  // 添加 stop() 方法保持兼容
  void stop() {
    key_sub_.reset();  // 取消订阅
    if (node_) {
      RCLCPP_INFO(node_->get_logger(), "KeyManager stopped");
    }
  }
};


#endif // KEY_DETECT_H


