// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <SDL2/SDL.h>
#include <SDL2/SDL_mixer.h>
#include <SDL2/SDL_ttf.h>

namespace minder1_franka_interface {

class SDL2Interface {

public:
  SDL2Interface();
  ~SDL2Interface();

  void start();

  void pauseLeft() const { *left_pause_switch_ = true; }

  void pauseRight() const { *right_pause_switch_ = true; }

  void resumeLeft() const { *left_pause_switch_ = false; }

  void resumeRight() const { *right_pause_switch_ = false; }

  bool isLeftActive() const { return *is_left_active_; }

  bool isRightActive() const { return *is_right_active_; }

  bool isRecordingActivated() const { return *is_recording_active_; }

  bool isActiveControlActivated() const { return *is_active_control_active_; }

  int getKeyframeID() const { return *key_frame_id_; }

private:
  SDL_Window *window_;
  SDL_Renderer *renderer_;

  Mix_Music *start_music_;
  Mix_Music *stop_music_;
  Mix_Music *key_frame_music_;

  TTF_Font *big_font_;
  TTF_Font *small_font_;

  std::shared_ptr<SDL_Color> inactive_color_;
  std::shared_ptr<SDL_Color> active_color_;
  std::shared_ptr<SDL_Color> pause_color_;
  std::shared_ptr<SDL_Color> bg_color_;
  std::shared_ptr<SDL_Color> fg_color_;

  std::shared_ptr<bool> is_left_active_;
  std::shared_ptr<bool> is_right_active_;

  std::shared_ptr<bool> left_switch_;
  std::shared_ptr<bool> right_switch_;

  std::shared_ptr<bool> left_pause_switch_;
  std::shared_ptr<bool> right_pause_switch_;

  std::shared_ptr<bool> is_recording_active_;
  std::shared_ptr<bool> is_active_control_active_;

  std::shared_ptr<int> key_frame_id_;

  void keyboardInputCb() const;

  void drawSquare(const int &x, const int &y, const int &size,
                  const SDL_Color &color, const std::string &text) const;

  void drawRect(const int &x, const int &y, const int &width, const int &height,
                const SDL_Color &color, const std::string &text) const;
};

} // namespace minder1_franka_interface
