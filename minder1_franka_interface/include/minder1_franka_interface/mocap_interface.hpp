// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "minder1_franka_interface/utils.hpp"

namespace minder1_franka_interface {

class MocapInterface final : public rclcpp::Node {

  using PoseStamped = geometry_msgs::msg::PoseStamped;
  using TransformStamped = geometry_msgs::msg::TransformStamped;

public:
  MocapInterface();
  ~MocapInterface() override;

  void start();

private:
  SDL_Window *window_;
  SDL_Renderer *renderer_;
  TTF_Font *font_;

  std::shared_ptr<SDL_Color> inactive_color_;
  std::shared_ptr<SDL_Color> active_color_;
  std::shared_ptr<SDL_Color> bg_color_;
  std::shared_ptr<SDL_Color> fg_color_;

  std::string left_hand_pose_stamped_topic_;
  std::string right_hand_pose_stamped_topic_;

  std::shared_ptr<Eigen::Matrix4d> left_hand_pose_;
  std::shared_ptr<Eigen::Matrix4d> right_hand_pose_;

  rclcpp::Subscription<PoseStamped>::SharedPtr left_hand_pose_subscriber_;
  rclcpp::Subscription<PoseStamped>::SharedPtr right_hand_pose_subscriber_;

  rclcpp::Publisher<TransformStamped>::SharedPtr left_hand_cmd_publisher_;
  rclcpp::Publisher<TransformStamped>::SharedPtr right_hand_cmd_publisher_;

  void leftHandPoseStampedCallback(const PoseStamped &msg);
  void rightHandPoseStampedCallback(const PoseStamped &msg);

  std::shared_ptr<bool> is_left_hand_active_;
  std::shared_ptr<bool> is_right_hand_active_;

  std::shared_ptr<bool> left_switch_;
  std::shared_ptr<bool> right_switch_;

  void keyboardInputCb();

  void drawSquare(const int &x, const int &y, const int &size,
                  const SDL_Color &color, const std::string &text) const;
};

} // namespace minder1_franka_interface
