// include/exp_interface/experiment_factory.h
#pragma once

#include "experiment_controller_base.h"
#include <map>
#include <functional>
#include <string>
#include <vector>
#include <memory>
#include <iostream>

/**
 * @brief 实验工厂类 - 单例模式
 */
class ExperimentFactory {
public:
  using CreatorFunc = std::function<ExperimentControllerBase::Ptr()>;

  static ExperimentFactory& instance();

  void registerExperiment(const std::string& name, CreatorFunc creator);
  ExperimentControllerBase::Ptr create(const std::string& name);
  std::vector<std::string> getAvailableTypes() const;
  bool isRegistered(const std::string& name) const;
  void printAvailableTypes() const;

private:
  ExperimentFactory();
  ~ExperimentFactory() = default;

  ExperimentFactory(const ExperimentFactory&) = delete;
  ExperimentFactory& operator=(const ExperimentFactory&) = delete;

  std::map<std::string, CreatorFunc> creators_;
};