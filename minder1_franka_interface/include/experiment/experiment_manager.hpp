// experiment_manager.hpp
#pragma once

#include "biceps_curl/biceps_curl_ros_interface.hpp"
#include <map>
#include <memory>
#include <string>
#include <algorithm>

/**
 * @brief 实验管理器 - 管理所有实验类型的ROS接口
 */
class ExperimentManager {
public:
    ExperimentManager() = default;

    /**
     * @brief 注册 Biceps Curl 实验
     */
    void registerBicepsCurl(std::shared_ptr<BicepsCurlExperimentController> controller) {
        bicepsCurlInterface_ = std::make_shared<BicepsCurlRosInterface>(controller);
        registeredExperiments_["BicepsCurl"] = "biceps_curl";
    }

    /**
     * @brief 获取 Biceps Curl ROS 接口
     */
    std::shared_ptr<BicepsCurlRosInterface> getBicepsCurlInterface() {
        return bicepsCurlInterface_;
    }

    /**
     * @brief 处理 ROS 命令（自动路由到正确的实验）
     * @param command 命令字符串，格式: experiment_name.action
     */
    bool handleCommand(const std::string& command) {
        // 检查是否是 biceps_curl 命令
        if (command.find("biceps_curl.") == 0) {
            if (bicepsCurlInterface_) {
                return bicepsCurlInterface_->handleCommand(command);
            }
            return false;
        }

        // 未来可以添加其他实验类型
        // if (command.find("shoulder_rehab.") == 0) { ... }

        return false;
    }

    /**
     * @brief 获取所有已注册实验的名称
     */
    std::vector<std::string> getExperimentNames() const {
        std::vector<std::string> names;
        for (const auto& pair : registeredExperiments_) {
            names.push_back(pair.first);
        }
        return names;
    }

    /**
     * @brief 获取指定实验的命令列表
     */
    std::vector<RosCommand> getCommandsForExperiment(const std::string& name) const {
        if (name == "BicepsCurl" && bicepsCurlInterface_) {
            return bicepsCurlInterface_->getAvailableCommands();
        }
        return {};
    }

    /**
     * @brief 获取所有活跃实验的状态
     */
    std::vector<ExperimentStatusInfo> getAllStatus() const {
        std::vector<ExperimentStatusInfo> statuses;

        if (bicepsCurlInterface_ && bicepsCurlInterface_->isActive()) {
            statuses.push_back(bicepsCurlInterface_->getStatus());
        }

        return statuses;
    }

    /**
     * @brief 检查是否有紧急停止请求
     */
    bool hasEmergencyStopRequest() {
        if (bicepsCurlInterface_) {
            return bicepsCurlInterface_->consumeEmergencyStopRequest();
        }
        return false;
    }

private:
    std::shared_ptr<BicepsCurlRosInterface> bicepsCurlInterface_;
    std::map<std::string, std::string> registeredExperiments_;  // displayName -> commandPrefix
};