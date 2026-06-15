// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#include <ament_index_cpp/get_package_share_directory.hpp>

#include "minder1_franka_interface/sdl2_interface.hpp"

namespace minder1_franka_interface {

SDL2Interface::SDL2Interface() {
  is_left_active_ = std::make_shared<bool>(false);
  is_right_active_ = std::make_shared<bool>(false);

  left_switch_ = std::make_shared<bool>(false);
  right_switch_ = std::make_shared<bool>(false);

  left_pause_switch_ = std::make_shared<bool>(false);
  right_pause_switch_ = std::make_shared<bool>(false);

  is_recording_active_ = std::make_shared<bool>(false);
  is_active_control_active_ = std::make_shared<bool>(false);

  key_frame_id_ = std::make_shared<int>(0);

  bg_color_ = std::make_shared<SDL_Color>(30, 30, 30, 255);
  fg_color_ = std::make_shared<SDL_Color>(230, 230, 230, 255);
  inactive_color_ = std::make_shared<SDL_Color>(80, 80, 90, 255);
  active_color_ = std::make_shared<SDL_Color>(10, 200, 30, 255);
  pause_color_ = std::make_shared<SDL_Color>(200, 195, 0, 255);

  // The initialization of these pointers should happen in `start`
  window_ = nullptr;
  renderer_ = nullptr;

  start_music_ = nullptr;
  stop_music_ = nullptr;
  key_frame_music_ = nullptr;

  big_font_ = nullptr;
  small_font_ = nullptr;
}

SDL2Interface::~SDL2Interface() {
  Mix_FreeMusic(start_music_);
  Mix_FreeMusic(stop_music_);
  Mix_FreeMusic(key_frame_music_);
  Mix_CloseAudio();

  TTF_CloseFont(big_font_);
  SDL_DestroyRenderer(renderer_);
  SDL_DestroyWindow(window_);
  SDL_Quit();
}

void SDL2Interface::start() {
  if (SDL_Init(SDL_INIT_AUDIO | SDL_INIT_VIDEO) < 0) {
    throw std::runtime_error("Could not init SDL");
  }

  if (Mix_OpenAudio(44100, MIX_DEFAULT_FORMAT, 2, 2048) < 0) {
    throw std::runtime_error("Could not open Mixer audio stream");
  }

  TTF_Init();

  SDL_Rect displayBounds;
  if (SDL_GetDisplayBounds(0, &displayBounds) != 0) {
    throw std::runtime_error("Could not get display bounds");
  }

  window_ = SDL_CreateWindow("SDL2 INTERFACE", displayBounds.w - 800, 0, 800,
                             500, SDL_WINDOW_SHOWN);
  renderer_ = SDL_CreateRenderer(window_, -1, SDL_RENDERER_ACCELERATED);

  // Sound to be played when starting ros bag recording
  const auto start_music_path =
      ament_index_cpp::get_package_share_directory("minder1_franka_interface") +
      "/assets/on.mp3";
  const auto stop_music_path =
      ament_index_cpp::get_package_share_directory("minder1_franka_interface") +
      "/assets/off.mp3";

  // Sound to be played when recording key frames
  const auto key_frame_music_path =
      ament_index_cpp::get_package_share_directory("minder1_franka_interface") +
      "/assets/key_frame.mp3";

  start_music_ = Mix_LoadMUS(start_music_path.c_str());
  stop_music_ = Mix_LoadMUS(stop_music_path.c_str());
  key_frame_music_ = Mix_LoadMUS(key_frame_music_path.c_str());

  if (!start_music_ || !stop_music_ || !key_frame_music_) {
    Mix_CloseAudio();
    throw std::runtime_error("Failed to load music");
  }

  const std::string font_path =
      ament_index_cpp::get_package_share_directory("minder1_franka_interface") +
      "/assets/RocketRinder.ttf";
  big_font_ = TTF_OpenFont(font_path.c_str(), 120);
  small_font_ = TTF_OpenFont(font_path.c_str(), 30);

  while (rclcpp::ok()) {
    keyboardInputCb();
  }
}

void SDL2Interface::keyboardInputCb() const {
  SDL_Event event;
  if (SDL_PollEvent(&event)) {
    switch (event.type) {
    case SDL_KEYDOWN:
      if (event.key.keysym.sym == SDLK_l) {
        if (!*left_pause_switch_) {
          *left_switch_ = true;
        }
      }
      if (event.key.keysym.sym == SDLK_r) {
        if (!*right_pause_switch_) {
          *right_switch_ = true;
        }
      }
      if (event.key.keysym.sym == SDLK_s) {
        *is_recording_active_ = !*is_recording_active_;
        if (*is_recording_active_) {
          Mix_PlayMusic(start_music_, 1);
        } else {
          Mix_PlayMusic(stop_music_, 1);
          *key_frame_id_ = 0;
        }
      }
      if (event.key.keysym.sym == SDLK_k) {
        if (*is_recording_active_) {
          *key_frame_id_ += 1;
          Mix_PlayMusic(key_frame_music_, 1);
        }
      }
      if (event.key.keysym.sym == SDLK_a){
          *is_active_control_active_ = !*is_active_control_active_;
      }
      break;
    case SDL_QUIT:
      SDL_Quit();
      break;
    default:
      break;
    }

    if (!*is_left_active_) {
      if (*left_switch_) {
        *left_switch_ = false;
        *is_left_active_ = true;
      }
    } else {
      if (*left_switch_) {
        *left_switch_ = false;
        *is_left_active_ = false;
      }
    }

    if (!*is_right_active_) {
      if (*right_switch_) {
        *right_switch_ = false;
        *is_right_active_ = true;
      }
    } else {
      if (*right_switch_) {
        *right_switch_ = false;
        *is_right_active_ = false;
      }
    }
  }

  SDL_SetRenderDrawColor(renderer_, bg_color_->r, bg_color_->g, bg_color_->b,
                         bg_color_->a);
  SDL_RenderClear(renderer_);

  if (*left_pause_switch_) {
    drawSquare(100, 100, 200, *pause_color_, "L");
  } else {
    if (*is_left_active_) {
      drawSquare(100, 100, 200, *active_color_, "L");
    } else {
      drawSquare(100, 100, 200, *inactive_color_, "L");
    }
  }

  if (*right_pause_switch_) {
    drawSquare(500, 100, 200, *pause_color_, "R");
  } else {
    if (*is_right_active_) {
      drawSquare(500, 100, 200, *active_color_, "R");
    } else {
      drawSquare(500, 100, 200, *inactive_color_, "R");
    }
  }

  if (*is_recording_active_) {
    drawRect(0, 420, 800, 80, *active_color_, "Recording");
  } else {
    drawRect(0, 420, 800, 80, *inactive_color_, "Ready");
  }

  if(*is_active_control_active_){
      drawRect(0, 320, 800, 80, *active_color_, "Teleoperation");
  }else{
      drawRect(0, 320, 800, 80, *inactive_color_, "Back to Home");
  }

  SDL_RenderPresent(renderer_);
}

void SDL2Interface::drawSquare(const int &x, const int &y, const int &size,
                               const SDL_Color &color,
                               const std::string &text) const {
  SDL_SetRenderDrawColor(renderer_, color.r, color.g, color.b, color.a);
  const SDL_Rect rect = {x, y, size, size};
  SDL_RenderFillRect(renderer_, &rect);

  SDL_Surface *surface =
      TTF_RenderText_Solid(big_font_, text.c_str(), *fg_color_);
  if (!surface) {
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

void SDL2Interface::drawRect(const int &x, const int &y, const int &width,
                             const int &height, const SDL_Color &color,
                             const std::string &text) const {
  SDL_SetRenderDrawColor(renderer_, color.r, color.g, color.b, color.a);
  const SDL_Rect rect = {x, y, width, height};
  SDL_RenderFillRect(renderer_, &rect);

  SDL_Surface *surface =
      TTF_RenderText_Solid(small_font_, text.c_str(), *fg_color_);
  if (!surface) {
    return;
  }

  const int text_width = surface->w;
  const int text_height = surface->h;
  SDL_Rect text_rect;
  text_rect.x = x + (width - text_width) / 2;
  text_rect.y = y + (height - text_height) / 2;
  text_rect.w = text_width;
  text_rect.h = text_height;

  SDL_Texture *texture = SDL_CreateTextureFromSurface(renderer_, surface);
  SDL_RenderCopy(renderer_, texture, nullptr, &text_rect);
  SDL_FreeSurface(surface);
  SDL_DestroyTexture(texture);
}

} // namespace minder1_franka_interface