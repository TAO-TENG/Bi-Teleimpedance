// src/exp_interface/bi_teleoperation_io.cpp
#include "exp_interface/bi_teleoperation_io.h"

#include "minder1_franka_interface/utils.hpp"

namespace {

constexpr const char* kInboundChannelsKey = "inbound_channels";
constexpr const char* kOutboundChannelsKey = "outbound_channels";
constexpr const char* kRoleKey = "role";
constexpr const char* kFrameIdKey = "frame_id";

}  // namespace

BiTeleoperationIO::ChannelType BiTeleoperationIO::parseType(const std::string& s) {
  if (s == "pose") return ChannelType::POSE;
  if (s == "velocity") return ChannelType::VELOCITY;
  if (s == "wrench") return ChannelType::WRENCH;
  if (s == "stiffness") return ChannelType::STIFFNESS;
  if (s == "damping") return ChannelType::DAMPING;
  return ChannelType::UNKNOWN;
}

const char* BiTeleoperationIO::typeName(ChannelType t) {
  switch (t) {
    case ChannelType::POSE: return "pose";
    case ChannelType::VELOCITY: return "velocity";
    case ChannelType::WRENCH: return "wrench";
    case ChannelType::STIFFNESS: return "stiffness";
    case ChannelType::DAMPING: return "damping";
    default: return "unknown";
  }
}

bool BiTeleoperationIO::declareAndGetString(rclcpp::Node* node,
                                            const std::string& name,
                                            const std::string& def,
                                            std::string& out) {
  try {
    if (!node->has_parameter(name)) {
      node->declare_parameter<std::string>(name, def);
    }
    node->get_parameter(name, out);
    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(),
                 "[BiTeleoperationIO] failed to declare/get param '%s': %s",
                 name.c_str(), e.what());
    out = def;
    return false;
  }
}

bool BiTeleoperationIO::declareAndGetStringList(rclcpp::Node* node,
                                                const std::string& name,
                                                std::vector<std::string>& out) {
  try {
    if (!node->has_parameter(name)) {
      node->declare_parameter<std::vector<std::string>>(name,
                                                        std::vector<std::string>{});
    }
    node->get_parameter(name, out);
    return true;
  } catch (const std::exception& e) {
    RCLCPP_ERROR(node->get_logger(),
                 "[BiTeleoperationIO] failed to declare/get param '%s': %s",
                 name.c_str(), e.what());
    out.clear();
    return false;
  }
}

bool BiTeleoperationIO::configure(rclcpp::Node* node, const std::string& prefix) {
  node_ = node;

  declareAndGetString(node, prefix + "." + kRoleKey, std::string("follower"), role_);
  declareAndGetString(node, prefix + "." + kFrameIdKey, std::string("tcp"), frame_id_);

  std::vector<std::string> inbound_names;
  std::vector<std::string> outbound_names;
  declareAndGetStringList(node, prefix + "." + kInboundChannelsKey, inbound_names);
  declareAndGetStringList(node, prefix + "." + kOutboundChannelsKey, outbound_names);

  for (const auto& name : inbound_names) {
    std::string type_param = prefix + ".inbound." + name + ".type";
    std::string topic_param = prefix + ".inbound." + name + ".topic";
    std::string type_str, topic_str;
    declareAndGetString(node, type_param, std::string(""), type_str);
    declareAndGetString(node, topic_param, std::string(""), topic_str);

    auto type = parseType(type_str);
    if (type == ChannelType::UNKNOWN) {
      RCLCPP_ERROR(node->get_logger(),
                   "[BiTeleoperationIO] inbound channel '%s' has unknown type '%s'",
                   name.c_str(), type_str.c_str());
      return false;
    }
    if (topic_str.empty()) {
      RCLCPP_ERROR(node->get_logger(),
                   "[BiTeleoperationIO] inbound channel '%s' has empty topic",
                   name.c_str());
      return false;
    }
    setupInbound(node, name, type, topic_str);
  }

  for (const auto& name : outbound_names) {
    std::string type_param = prefix + ".outbound." + name + ".type";
    std::string topic_param = prefix + ".outbound." + name + ".topic";
    std::string source_param = prefix + ".outbound." + name + ".source";
    std::string type_str, topic_str, source_str;
    declareAndGetString(node, type_param, std::string(""), type_str);
    declareAndGetString(node, topic_param, std::string(""), topic_str);
    declareAndGetString(node, source_param, std::string(""), source_str);

    auto type = parseType(type_str);
    if (type == ChannelType::UNKNOWN) {
      RCLCPP_ERROR(node->get_logger(),
                   "[BiTeleoperationIO] outbound channel '%s' has unknown type '%s'",
                   name.c_str(), type_str.c_str());
      return false;
    }
    if (topic_str.empty()) {
      RCLCPP_ERROR(node->get_logger(),
                   "[BiTeleoperationIO] outbound channel '%s' has empty topic",
                   name.c_str());
      return false;
    }

    setupOutbound(node, name, type, topic_str);
    outbound_.push_back({name, type, source_str, topic_str});
  }

  // Apply dict
  declareAndGetString(node, prefix + ".apply.pose", std::string(""), apply_pose_);
  declareAndGetString(node, prefix + ".apply.velocity", std::string(""), apply_velocity_);
  declareAndGetString(node, prefix + ".apply.wrench", std::string(""), apply_wrench_);
  declareAndGetString(node, prefix + ".apply.stiffness", std::string(""), apply_stiffness_);
  declareAndGetString(node, prefix + ".apply.damping", std::string(""), apply_damping_);

  RCLCPP_INFO(node->get_logger(),
              "[BiTeleoperationIO] configured: role=%s, inbound=%zu, outbound=%zu, "
              "apply{pose=%s,vel=%s,wrench=%s,K=%s,D=%s}",
              role_.c_str(), inbound_names.size(), outbound_names.size(),
              apply_pose_.c_str(), apply_velocity_.c_str(), apply_wrench_.c_str(),
              apply_stiffness_.c_str(), apply_damping_.c_str());
  return true;
}

void BiTeleoperationIO::setupInbound(rclcpp::Node* node,
                                     const std::string& name,
                                     ChannelType type,
                                     const std::string& topic) {
  if (type == ChannelType::POSE) {
    auto latched = std::make_shared<PoseLatched>();
    pose_inbound_[name] = latched;
    auto sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        topic, rclcpp::QoS(10),
        [latched](const geometry_msgs::msg::PoseStamped& msg) {
          Eigen::Matrix4d T;
          minder1_franka_interface::geometryPoseToEigenMatrix(msg.pose, T);
          std::lock_guard<std::mutex> lock(latched->mtx);
          latched->value = T;
          latched->has_data = true;
        });
    pose_subs_.push_back(sub);
  } else {
    // velocity / wrench / stiffness / damping share WrenchStamped
    auto latched = std::make_shared<Vec6Latched>();
    vec6_inbound_[name] = latched;
    auto sub = node->create_subscription<geometry_msgs::msg::WrenchStamped>(
        topic, rclcpp::QoS(10),
        [latched](const geometry_msgs::msg::WrenchStamped& msg) {
          Eigen::Matrix<double, 6, 1> v;
          v << msg.wrench.force.x, msg.wrench.force.y, msg.wrench.force.z,
              msg.wrench.torque.x, msg.wrench.torque.y, msg.wrench.torque.z;
          std::lock_guard<std::mutex> lock(latched->mtx);
          latched->value = v;
          latched->has_data = true;
        });
    wrench_subs_.push_back(sub);
  }
  RCLCPP_INFO(node->get_logger(),
              "[BiTeleoperationIO] inbound '%s' (%s) <- %s",
              name.c_str(), typeName(type), topic.c_str());
}

void BiTeleoperationIO::setupOutbound(rclcpp::Node* node,
                                      const std::string& name,
                                      ChannelType type,
                                      const std::string& topic) {
  if (type == ChannelType::POSE) {
    pose_pubs_[name] =
        node->create_publisher<geometry_msgs::msg::PoseStamped>(topic, rclcpp::QoS(10));
  } else {
    wrench_pubs_[name] =
        node->create_publisher<geometry_msgs::msg::WrenchStamped>(topic, rclcpp::QoS(10));
  }
  RCLCPP_INFO(node->get_logger(),
              "[BiTeleoperationIO] outbound '%s' (%s) -> %s",
              name.c_str(), typeName(type), topic.c_str());
}

bool BiTeleoperationIO::getPose(const std::string& channel,
                                Eigen::Matrix4d& out) const {
  auto it = pose_inbound_.find(channel);
  if (it == pose_inbound_.end()) return false;
  std::lock_guard<std::mutex> lock(it->second->mtx);
  if (!it->second->has_data) return false;
  out = it->second->value;
  return true;
}

bool BiTeleoperationIO::getVector6(const std::string& channel,
                                   Eigen::Matrix<double, 6, 1>& out) const {
  auto it = vec6_inbound_.find(channel);
  if (it == vec6_inbound_.end()) return false;
  std::lock_guard<std::mutex> lock(it->second->mtx);
  if (!it->second->has_data) return false;
  out = it->second->value;
  return true;
}

void BiTeleoperationIO::publishPose(const std::string& channel,
                                    const Eigen::Matrix4d& T,
                                    const rclcpp::Time& stamp) {
  auto it = pose_pubs_.find(channel);
  if (it == pose_pubs_.end()) return;
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id_;
  minder1_franka_interface::eigenMatrixToGeometryPose(T, msg.pose);
  it->second->publish(msg);
}

void BiTeleoperationIO::publishVector6(const std::string& channel,
                                       const Eigen::Matrix<double, 6, 1>& v,
                                       const rclcpp::Time& stamp) {
  auto it = wrench_pubs_.find(channel);
  if (it == wrench_pubs_.end()) return;
  geometry_msgs::msg::WrenchStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id_;
  msg.wrench.force.x = v[0];
  msg.wrench.force.y = v[1];
  msg.wrench.force.z = v[2];
  msg.wrench.torque.x = v[3];
  msg.wrench.torque.y = v[4];
  msg.wrench.torque.z = v[5];
  it->second->publish(msg);
}
