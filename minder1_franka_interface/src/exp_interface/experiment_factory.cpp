// src/exp_interface/experiment_factory.cpp
#include "exp_interface/experiment_factory.h"
#include "exp_interface/biceps_curl_experiment.h"
#include "exp_interface/teleoperation_experiment.h"
#include <iostream>

ExperimentFactory& ExperimentFactory::instance() {
    static ExperimentFactory factory;
    return factory;
}

ExperimentFactory::ExperimentFactory() {
    // 注册 biceps_curl 实验
    registerExperiment("biceps_curl", []() {
        return std::make_shared<BicepsCurlExperiment>();
    });

    // 注册 teleoperation 实验
    registerExperiment("teleoperation", []() {
        return std::make_shared<TeleoperationExperiment>();
    });

    std::cout << "[ExperimentFactory] Initialized with "
              << creators_.size() << " experiment types" << std::endl;
}

void ExperimentFactory::registerExperiment(const std::string& name, CreatorFunc creator) {
    if (creators_.find(name) != creators_.end()) {
        std::cerr << "[ExperimentFactory] Warning: Overwriting existing experiment type: "
                  << name << std::endl;
    }
    creators_[name] = creator;
}

ExperimentControllerBase::Ptr ExperimentFactory::create(const std::string& name) {
    auto it = creators_.find(name);
    if (it != creators_.end()) {
        std::cout << "[ExperimentFactory] Creating experiment: " << name << std::endl;
        return it->second();
    }

    std::cerr << "[ExperimentFactory] Error: Unknown experiment type: " << name << std::endl;
    printAvailableTypes();
    return nullptr;
}

std::vector<std::string> ExperimentFactory::getAvailableTypes() const {
    std::vector<std::string> types;
    types.reserve(creators_.size());
    for (const auto& p : creators_) {
        types.push_back(p.first);
    }
    return types;
}

bool ExperimentFactory::isRegistered(const std::string& name) const {
    return creators_.find(name) != creators_.end();
}

void ExperimentFactory::printAvailableTypes() const {
    std::cout << "[ExperimentFactory] Available experiment types:" << std::endl;
    for (const auto& p : creators_) {
        std::cout << "  - " << p.first << std::endl;
    }
}