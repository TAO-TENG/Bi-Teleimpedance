// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include "minder1_franka_interface/control_options.hpp"

#include <spdlog/logger.h>

#include <algorithm>

namespace minder1_franka_interface {

int ControlTypeOptions::getType(const std::string &type_str) {
  int idx = -1;
  const auto iterator =
      std::find(control_types_.begin(), control_types_.end(), type_str);
  if (iterator != control_types_.end()) {
    idx = static_cast<int>(distance(control_types_.begin(), iterator));
  }
  return idx;
}

void ControlTypeOptions::showValidTypes(const rclcpp::Logger &logger) const {
  RCLCPP_INFO(logger, "Valid control types:");
  logArrayLike(logger, control_types_);
}
} // namespace minder1_franka_interface
