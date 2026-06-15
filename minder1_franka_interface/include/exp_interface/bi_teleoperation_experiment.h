// include/exp_interface/bi_teleoperation_experiment.h
#pragma once

#include "exp_interface/bi_teleoperation_io.h"
#include "exp_interface/impedance_experiment_base.h"
#include "exp_interface/teleoperation_experiment_controller.hpp"

#include <memory>

/**
 * @brief 双向遥操作实验。
 *
 * 与 TeleoperationExperiment 结构同构、但流量方向和阻抗参数可配：
 *   - leader → follower: position / velocity / K_tele（典型默认）
 *   - follower → leader: D_tele / 力反馈
 * 实际 channel → consumer 的映射由 BiTeleoperationIO 从 ROS 参数加载，
 * 上层 Python 也可以接管 K_tele / D_tele。
 *
 * 现有 TeleoperationExperiment 完全不动；本类自注册到 ExperimentFactory，
 * 通过 launch 参数 `experiment_type: "bi_teleoperation"` 选用。
 */
class BiTeleoperationExperiment : public ImpedanceExperimentBase {
 public:
  using Ptr = std::shared_ptr<BiTeleoperationExperiment>;

  BiTeleoperationExperiment() = default;
  ~BiTeleoperationExperiment() override = default;

 protected:
  bool loadExperimentParameters() override;
  bool initializeExperiment() override;
  void updateExperimentState() override;
  void computeDesiredState() override;
  Eigen::Matrix<double, 6, 1> computeImpedanceForce() override;
  void recordExperimentData() override;
  void publishRosTopics() override;
  void shutdownExperiment() override;
  void handleControlStartup() override;

 private:
  void handleTrajectorySetup();
  void applyInboundOverrides();
  void publishOutbound(const rclcpp::Time& stamp);

  std::shared_ptr<TeleoperationExperimentController> controller_;
  BiTeleoperationIO io_;

  Record::File_Handle record_exp_state_;
  Record::File_Handle record_exp_data_;
  Record::File_Handle record_applied_K_;
  Record::File_Handle record_applied_D_;

  double Y_axis_bias_ = 0.0;

  // 标记本周期是否真的应用了外部 K/D（仅记录用）
  bool applied_K_this_cycle_ = false;
  bool applied_D_this_cycle_ = false;
  Eigen::Matrix<double, 6, 1> last_applied_K_ = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> last_applied_D_ = Eigen::Matrix<double, 6, 1>::Zero();
};
