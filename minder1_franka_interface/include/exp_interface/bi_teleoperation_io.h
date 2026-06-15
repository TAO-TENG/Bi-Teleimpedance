// include/exp_interface/bi_teleoperation_io.h
#pragma once

#include <Eigen/Dense>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

/**
 * @brief 双向遥操作的可配置 I/O 层。
 *
 * 在新实验自身的 ROS 节点上创建一组 inbound 订阅和 outbound 发布；通道（channel）
 * 与消费者（external_target_pose / target_K_ 等）的映射全部来自 ROS 参数，便于
 * 在 launch 文件里切换“K_tele 来自对端”还是“K_tele 来自 Python”等拓扑。
 *
 * 支持的通道 type：
 *   - "pose"      —— geometry_msgs/PoseStamped
 *   - "velocity"  —— geometry_msgs/WrenchStamped（前 3 维平动，后 3 维旋转）
 *   - "wrench"    —— geometry_msgs/WrenchStamped
 *   - "stiffness" —— geometry_msgs/WrenchStamped（前 3 维 trans 对角，后 3 维 rot 对角）
 *   - "damping"   —— geometry_msgs/WrenchStamped（同上）
 *
 * 支持的 outbound source（来自实验持有的 arm_ / adpt_imp_）：
 *   - "actual_position"  —— arm_->tcp->actual->position.T()       （Pose 通道）
 *   - "actual_velocity"  —— arm_->tcp->actual->vel                （Wrench-like 通道）
 *   - "actual_force"     —— arm_->tcp->actual->force              （Wrench-like 通道）
 *   - "param_stiffness"  —— adpt_imp_->K()                        （Wrench-like 通道）
 *   - "param_damping"    —— adpt_imp_->D()                        （Wrench-like 通道）
 *
 * apply 字典里只有 5 个键："pose" / "velocity" / "wrench" / "stiffness" / "damping"，
 * 取值是某个 inbound channel 的名字（空字符串表示不应用）。
 */
class BiTeleoperationIO {
 public:
  enum class ChannelType {
    POSE,
    VELOCITY,
    WRENCH,
    STIFFNESS,
    DAMPING,
    UNKNOWN,
  };

  static ChannelType parseType(const std::string& s);
  static const char* typeName(ChannelType t);

  BiTeleoperationIO() = default;
  ~BiTeleoperationIO() = default;

  /**
   * @brief 从 ROS 参数加载配置并创建订阅/发布。每个实验生命周期内仅调用一次。
   * @return true 成功；false 配置有误（参数缺失、类型未识别等）
   */
  bool configure(rclcpp::Node* node,
                 const std::string& prefix = "bi_teleoperation");

  // ====== Inbound getters（thread-safe；返回 false 表示还没收到过该通道的消息） ======
  bool getPose(const std::string& channel, Eigen::Matrix4d& out) const;
  bool getVector6(const std::string& channel,
                  Eigen::Matrix<double, 6, 1>& out) const;

  // ====== Outbound publish helpers ======
  void publishPose(const std::string& channel,
                   const Eigen::Matrix4d& T,
                   const rclcpp::Time& stamp);
  void publishVector6(const std::string& channel,
                      const Eigen::Matrix<double, 6, 1>& v,
                      const rclcpp::Time& stamp);

  // ====== Apply-dict accessors（返回声明的 inbound channel 名，空表示不应用） ======
  const std::string& applyPose() const { return apply_pose_; }
  const std::string& applyVelocity() const { return apply_velocity_; }
  const std::string& applyWrench() const { return apply_wrench_; }
  const std::string& applyStiffness() const { return apply_stiffness_; }
  const std::string& applyDamping() const { return apply_damping_; }

  // ====== Outbound channel 元信息（供实验侧驱动发布） ======
  struct OutboundChannel {
    std::string name;
    ChannelType type = ChannelType::UNKNOWN;
    std::string source;   // 例：actual_position / param_stiffness
    std::string topic;
  };
  const std::vector<OutboundChannel>& outbound() const { return outbound_; }

  const std::string& role() const { return role_; }
  const std::string& frame_id() const { return frame_id_; }

 private:
  using PoseSub = rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr;
  using WrenchSub = rclcpp::Subscription<geometry_msgs::msg::WrenchStamped>::SharedPtr;
  using PosePub = rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr;
  using WrenchPub = rclcpp::Publisher<geometry_msgs::msg::WrenchStamped>::SharedPtr;

  struct PoseLatched {
    mutable std::mutex mtx;
    bool has_data = false;
    Eigen::Matrix4d value = Eigen::Matrix4d::Identity();
  };
  struct Vec6Latched {
    mutable std::mutex mtx;
    bool has_data = false;
    Eigen::Matrix<double, 6, 1> value = Eigen::Matrix<double, 6, 1>::Zero();
  };

  bool declareAndGetString(rclcpp::Node* node,
                           const std::string& name,
                           const std::string& def,
                           std::string& out);
  bool declareAndGetStringList(rclcpp::Node* node,
                               const std::string& name,
                               std::vector<std::string>& out);

  void setupInbound(rclcpp::Node* node,
                    const std::string& name,
                    ChannelType type,
                    const std::string& topic);
  void setupOutbound(rclcpp::Node* node,
                     const std::string& name,
                     ChannelType type,
                     const std::string& topic);

  rclcpp::Node* node_ = nullptr;
  std::string role_;
  std::string frame_id_ = "tcp";

  // Inbound subscriptions and latched values
  std::map<std::string, std::shared_ptr<PoseLatched>> pose_inbound_;
  std::map<std::string, std::shared_ptr<Vec6Latched>> vec6_inbound_;
  std::vector<PoseSub> pose_subs_;
  std::vector<WrenchSub> wrench_subs_;

  // Outbound publishers
  std::map<std::string, PosePub> pose_pubs_;
  std::map<std::string, WrenchPub> wrench_pubs_;
  std::vector<OutboundChannel> outbound_;

  // Apply dict
  std::string apply_pose_;
  std::string apply_velocity_;
  std::string apply_wrench_;
  std::string apply_stiffness_;
  std::string apply_damping_;
};
