// experiment_control_interface.hpp
#pragma once

#include <string>
#include <vector>
#include <functional>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

/**
 * @brief 实验命令结构体
 */
struct ExperimentCommand {
    std::string name;           // 命令名称（用于ROS消息）
    std::string displayName;    // 显示名称（用于UI按钮）
    std::string description;    // 描述
    bool requiresConfirmation;  // 是否需要确认

    ExperimentCommand(const std::string& n, const std::string& dn,
                      const std::string& desc = "", bool confirm = false)
        : name(n), displayName(dn), description(desc), requiresConfirmation(confirm) {}
};

/**
 * @brief 实验状态结构体
 */
struct ExperimentStatus {
    std::string experimentName;
    std::string currentState;
    std::string currentPhase;
    int currentLap;
    int totalLaps;
    double progress;  // 0.0 - 1.0
    std::string statusMessage;
    bool isRunning;
    bool isPaused;
    bool isCompleted;

    std::string toDisplayString() const {
        std::ostringstream oss;
        oss << "[" << experimentName << "] ";
        oss << "State: " << currentState;
        if (!currentPhase.empty()) {
            oss << " | Phase: " << currentPhase;
        }
        if (totalLaps > 0) {
            oss << " | Lap: " << currentLap << "/" << totalLaps;
        }
        oss << " | Progress: " << std::fixed << std::setprecision(1) << (progress * 100) << "%";
        if (!statusMessage.empty()) {
            oss << " | " << statusMessage;
        }
        return oss.str();
    }
};

/**
 * @brief 实验控制接口基类
 * 所有实验类型都需要继承此接口
 */
class ExperimentControlInterface {
public:
    virtual ~ExperimentControlInterface() = default;

    // ========== 基本信息 ==========
    virtual std::string getExperimentName() const = 0;
    virtual std::string getExperimentDescription() const = 0;

    // ========== 命令定义 ==========
    virtual std::vector<ExperimentCommand> getAvailableCommands() const = 0;

    // ========== 命令处理 ==========
    virtual bool handleCommand(const std::string& command) = 0;

    // ========== 状态查询 ==========
    virtual ExperimentStatus getStatus() const = 0;
    virtual bool isActive() const = 0;

    // ========== 生命周期 ==========
    virtual void reset() = 0;
};

/**
 * @brief 实验控制基类 - 提供通用实现
 */
class ExperimentControlBase : public ExperimentControlInterface {
public:
    ExperimentControlBase(const std::string& name, const std::string& description)
        : experimentName_(name), experimentDescription_(description), isActive_(false) {}

    std::string getExperimentName() const override { return experimentName_; }
    std::string getExperimentDescription() const override { return experimentDescription_; }
    bool isActive() const override { return isActive_; }

protected:
    std::string experimentName_;
    std::string experimentDescription_;
    bool isActive_;
    ExperimentStatus status_;
};