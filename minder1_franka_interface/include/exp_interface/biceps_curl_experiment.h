// biceps_curl_experiment.h
#pragma once

#include "impedance_experiment_base.h"
#include "biceps_curl_experiment_control.hpp"

class BicepsCurlExperiment : public ImpedanceExperimentBase {
public:
  using ImpedanceExperimentBase::ImpedanceExperimentBase;
  virtual ~BicepsCurlExperiment() = default;

protected:
  // ===== 必须实现的纯虚函数 =====
  bool loadExperimentParameters() override;
  bool initializeExperiment() override;
  void updateExperimentState() override;
  void computeDesiredState() override;
  void recordExperimentData() override;

  // ===== 可选重写的虚函数 =====
  Eigen::Matrix<double, 6, 1> computeImpedanceForce() override;
  void shutdownExperiment() override;
  void handleControlStartup() override;
  void publishRosTopics() override;

private:
  // ===== 私有辅助函数 =====
  void handleTrajectorySetup();
  void handleSyncFittedData();
  void handleImpedanceSwitch();

  // ===== 实验特定成员 =====
  std::shared_ptr<BicepsCurlExperimentController> controller_;

  // 实验参数
  double bias_force_ = 0.0;
  Eigen::Vector3d circleVector_ = Eigen::Vector3d::Zero();
  double circleRadius_ = 0.1;

  // 同步相关
  std::vector<double> fittedData_;

  // 记录句柄
  Record::File_Handle record_exp_state_;
  Record::File_Handle record_exp_data_;
};