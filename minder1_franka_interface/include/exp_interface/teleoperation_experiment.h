// include/exp_interface/teleoperation_experiment.h
#pragma once

#include "exp_interface/impedance_experiment_base.h"
#include "exp_interface/teleoperation_experiment_controller.hpp"
#include <memory>

/**
 * @brief 同构双臂遥操作实验
 */
class TeleoperationExperiment : public ImpedanceExperimentBase {
public:
  using Ptr = std::shared_ptr<TeleoperationExperiment>;

  TeleoperationExperiment() = default;
  ~TeleoperationExperiment() override = default;

protected:
  // ========== 实现基类的纯虚函数 ==========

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

  std::shared_ptr<TeleoperationExperimentController> controller_;

  // 数据记录文件句柄 - 使用正确的类型
  Record::File_Handle record_exp_state_;
  Record::File_Handle record_exp_data_;
  double Y_axis_bias_;
};