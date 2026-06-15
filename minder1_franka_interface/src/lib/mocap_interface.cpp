// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "minder1_franka_interface/mocap_interface.hpp"

namespace minder1_franka_interface {

MocapInterface::MocapInterface() : Node("mocap_interface") {
  this->declare_parameter("left_hand_pose_stamped_topic",
                          "/vrpn_mocap/LeftHand/pose");
  this->declare_parameter("right_hand_pose_stamped_topic",
                          "/vrpn_mocap/RightHand/pose");

  this->get_parameter("left_hand_pose_stamped_topic",
                      left_hand_pose_stamped_topic_);
  this->get_parameter("right_hand_pose_stamped_topic",
                      right_hand_pose_stamped_topic_);

  is_left_hand_active_ = std::make_shared<bool>(false);
  is_right_hand_active_ = std::make_shared<bool>(false);

  left_switch_ = std::make_shared<bool>(false);
  right_switch_ = std::make_shared<bool>(false);

  bg_color_ = std::make_shared<SDL_Color>(30, 30, 30, 255);
  fg_color_ = std::make_shared<SDL_Color>(230, 230, 230, 255);
  inactive_color_ = std::make_shared<SDL_Color>(80, 80, 90, 255);
  active_color_ = std::make_shared<SDL_Color>(10, 200, 30, 255);

  // The initialization of these pointers should happen in `start`
  window_ = nullptr;
  renderer_ = nullptr;
  font_ = nullptr;

  left_hand_cmd_publisher_ = this->create_publisher<TransformStamped>(
      "/left_arm/control_interface/relative_transform_commands", 10);

  right_hand_cmd_publisher_ = this->create_publisher<TransformStamped>(
      "/right_arm/control_interface/relative_transform_commands", 10);

  // Should be the same as vrpn server
  left_hand_pose_subscriber_ = this->create_subscription<PoseStamped>(
      left_hand_pose_stamped_topic_, rclcpp::SensorDataQoS(),
      [this](const PoseStamped &msg) { leftHandPoseStampedCallback(msg); });

  right_hand_pose_subscriber_ = this->create_subscription<PoseStamped>(
      right_hand_pose_stamped_topic_, rclcpp::SensorDataQoS(),
      [this](const PoseStamped &msg) { rightHandPoseStampedCallback(msg); });
}

MocapInterface::~MocapInterface() {
  TTF_CloseFont(font_);
  SDL_DestroyRenderer(renderer_);
  SDL_DestroyWindow(window_);
  SDL_Quit();
}

void MocapInterface::start() {
  if (SDL_Init(SDL_INIT_VIDEO) < 0) {
    throw std::runtime_error("Could not init SDL");
  }
  TTF_Init();

  window_ =
      SDL_CreateWindow("MOCAP INTERFACE", 0, 0, 800, 400, SDL_WINDOW_SHOWN);
  renderer_ = SDL_CreateRenderer(window_, -1, SDL_RENDERER_ACCELERATED);
  const std::string font_path =
      ament_index_cpp::get_package_share_directory("minder1_franka_interface") +
      "/assets/RocketRinder.ttf";
  font_ = TTF_OpenFont(font_path.c_str(), 120);

  while (rclcpp::ok()) {
    keyboardInputCb();
  }
}

void MocapInterface::leftHandPoseStampedCallback(const PoseStamped &msg) {
  if (!*is_left_hand_active_) {
    return;
  }

  if (!left_hand_pose_) {
    Eigen::Matrix4d m;
    geometryPoseToEigenMatrix(msg.pose, m);
    left_hand_pose_ = std::make_shared<Eigen::Matrix4d>(m);
  }

  Eigen::Matrix4d o_T_hand;
  geometryPoseToEigenMatrix(msg.pose, o_T_hand);

  // o_T_ref == first hand_pose_
  const Eigen::Matrix4d ref_T_hand = left_hand_pose_->inverse() * o_T_hand;

  TransformStamped cmd;
  eigenMatrixToGeometryTransform(ref_T_hand, cmd.transform);

  left_hand_cmd_publisher_->publish(cmd);
}

void MocapInterface::rightHandPoseStampedCallback(const PoseStamped &msg) {
  if (!*is_right_hand_active_) {
    return;
  }

  if (!right_hand_pose_) {
    Eigen::Matrix4d m;
    geometryPoseToEigenMatrix(msg.pose, m);
    right_hand_pose_ = std::make_shared<Eigen::Matrix4d>(m);
  }

  Eigen::Matrix4d o_T_hand;
  geometryPoseToEigenMatrix(msg.pose, o_T_hand);

  // o_T_ref == first hand_pose_
  const Eigen::Matrix4d ref_T_hand = right_hand_pose_->inverse() * o_T_hand;

  TransformStamped cmd;
  eigenMatrixToGeometryTransform(ref_T_hand, cmd.transform);

  right_hand_cmd_publisher_->publish(cmd);
}

void MocapInterface::keyboardInputCb() {
  SDL_Event event;
  if (SDL_PollEvent(&event)) {
    switch (event.type) {
    case SDL_KEYDOWN:
      if (event.key.keysym.sym == SDLK_l) {
        *left_switch_ = true;
      }
      if (event.key.keysym.sym == SDLK_r) {
        *right_switch_ = true;
      }
      break;
    case SDL_QUIT:
      SDL_Quit();
      break;
    default:
      break;
    }

    if (!*is_left_hand_active_) {
      if (*left_switch_) {
        *left_switch_ = false;
        *is_left_hand_active_ = true;
        left_hand_pose_.reset();
        RCLCPP_INFO(this->get_logger(), "LEFT HAND ONLINE");
      }
    } else {
      if (*left_switch_) {
        *left_switch_ = false;
        *is_left_hand_active_ = false;
        left_hand_pose_.reset();
        RCLCPP_INFO(this->get_logger(), "LEFT HAND offline");
      }
    }

    if (!*is_right_hand_active_) {
      if (*right_switch_) {
        *right_switch_ = false;
        *is_right_hand_active_ = true;
        right_hand_pose_.reset();
        RCLCPP_INFO(this->get_logger(), "RIGHT HAND ONLINE");
      }
    } else {
      if (*right_switch_) {
        *right_switch_ = false;
        *is_right_hand_active_ = false;
        right_hand_pose_.reset();
        RCLCPP_INFO(this->get_logger(), "RIGHT HAND offline");
      }
    }
  }

  SDL_SetRenderDrawColor(renderer_, bg_color_->r, bg_color_->g, bg_color_->b,
                         bg_color_->a);
  SDL_RenderClear(renderer_);

  if (*is_left_hand_active_) {
    drawSquare(100, 100, 200, *active_color_, "L");
  } else {
    drawSquare(100, 100, 200, *inactive_color_, "L");
  }
  if (*is_right_hand_active_) {
    drawSquare(500, 100, 200, *active_color_, "R");
  } else {
    drawSquare(500, 100, 200, *inactive_color_, "R");
  }
  SDL_RenderPresent(renderer_);
}

void MocapInterface::drawSquare(const int &x, const int &y, const int &size,
                                const SDL_Color &color,
                                const std::string &text) const {
  SDL_SetRenderDrawColor(renderer_, color.r, color.g, color.b, color.a);
  const SDL_Rect rect = {x, y, size, size};
  SDL_RenderFillRect(renderer_, &rect);

  SDL_Surface *surface = TTF_RenderText_Solid(font_, text.c_str(), *fg_color_);
  if (!surface) {
    RCLCPP_ERROR_STREAM(this->get_logger(),
                        "TTF_RenderText_Solid Error: " << TTF_GetError());
    return;
  }

  const int text_width = surface->w;
  const int text_height = surface->h;
  SDL_Rect text_rect;
  text_rect.x = x + (size - text_width) / 2;
  text_rect.y = y + (size - text_height) / 2;
  text_rect.w = text_width;
  text_rect.h = text_height;

  SDL_Texture *texture = SDL_CreateTextureFromSurface(renderer_, surface);
  SDL_RenderCopy(renderer_, texture, nullptr, &text_rect);
  SDL_FreeSurface(surface);
  SDL_DestroyTexture(texture);
}

} // namespace minder1_franka_interface