// biceps_curl_ros_interface.hpp
#pragma once

#include "../exp_interface/biceps_curl_experiment_control.hpp"
#include <atomic>
#include <mutex>
#include <functional>
#include <string>
#include <sstream>
#include <iomanip>

/**
 * @brief 实验状态信息结构体（用于ROS发布）
 */
struct ExperimentStatusInfo {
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
    bool isError;

    // 额外的实验数据
    double currentAngle;
    double targetAngle;
    bool movingUp;
    double curlRadius;
    Eigen::Vector3d elbowPosition;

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

    std::string toJsonString() const {
        std::ostringstream oss;
        oss << "{";
        oss << "\"experiment\":\"" << experimentName << "\",";
        oss << "\"state\":\"" << currentState << "\",";
        oss << "\"phase\":\"" << currentPhase << "\",";
        oss << "\"lap\":" << currentLap << ",";
        oss << "\"totalLaps\":" << totalLaps << ",";
        oss << "\"progress\":" << std::fixed << std::setprecision(3) << progress << ",";
        oss << "\"isRunning\":" << (isRunning ? "true" : "false") << ",";
        oss << "\"isPaused\":" << (isPaused ? "true" : "false") << ",";
        oss << "\"isCompleted\":" << (isCompleted ? "true" : "false") << ",";
        oss << "\"angle\":" << std::fixed << std::setprecision(2) << (currentAngle * 180.0 / M_PI) << ",";
        oss << "\"movingUp\":" << (movingUp ? "true" : "false");
        oss << "}";
        return oss.str();
    }
};

/**
 * @brief ROS命令定义
 */
struct RosCommand {
    std::string name;           // 命令名称（ROS消息内容）
    std::string displayName;    // 显示名称（UI按钮）
    std::string description;    // 描述
    bool requiresConfirmation;  // 是否需要确认

    RosCommand(const std::string& n, const std::string& dn,
               const std::string& desc = "", bool confirm = false)
        : name(n), displayName(dn), description(desc), requiresConfirmation(confirm) {}
};

/**
 * @brief Biceps Curl 实验的 ROS 接口适配器
 *        将 ROS 消息转换为 Controller 的事件/命令
 */
class BicepsCurlRosInterface {
public:
    BicepsCurlRosInterface(std::shared_ptr<BicepsCurlExperimentController> controller)
        : controller_(controller)
        , emergencyStopRequested_(false)
        , statusMessage_("Initialized") {
        initializeCommands();
    }

    // ========== 命令定义 ==========

    std::vector<RosCommand> getAvailableCommands() const {
        return commands_;
    }

    static std::vector<RosCommand> getCommandDefinitions() {
        return {
            {"biceps_curl.start", "Start Workflow", "Start the experiment workflow (move to init)", false},
            {"biceps_curl.free_drag", "Toggle Free Drag", "Enter/Exit free drag mode", false},
            {"biceps_curl.record", "Toggle Recording", "Start/Stop trajectory recording", false},
            {"biceps_curl.start_experiment", "Start Exercise", "Start the biceps curl exercise", true},
            {"biceps_curl.pause", "Pause", "Pause the exercise", false},
            {"biceps_curl.resume", "Resume", "Resume the paused exercise", false},
            {"biceps_curl.stop", "Stop", "Stop the experiment gracefully", false},
            {"biceps_curl.emergency_stop", "EMERGENCY STOP", "Immediate stop", true},
            {"biceps_curl.reset", "Reset", "Reset experiment to initial state", true},
            {"biceps_curl.status", "Get Status", "Print current status", false}
        };
    }

    // ========== 命令处理 ==========

    /**
     * @brief 处理来自ROS的命令
     * @param command 命令字符串
     * @return 是否成功处理
     */
    bool handleCommand(const std::string& command) {
        std::lock_guard<std::mutex> lock(mutex_);

        auto& stateMachine = controller_->getStateMachine();

        if (command == "biceps_curl.start") {
            return handleStart(stateMachine);
        }
        else if (command == "biceps_curl.enable_free_drag") {
            return handleFreeDrag(stateMachine);
        }
        else if (command == "biceps_curl.start_recording" || command == "biceps_curl.stop_recording") {
            return handleRecord(stateMachine);
        }
        else if (command == "biceps_curl.moving_to_exp_start") {
          return handleToFitStart(stateMachine);
        }
        else if (command == "biceps_curl.run_experiment") {
            return handleStartExperiment(stateMachine);
        }
        else if (command == "biceps_curl.pause") {
            return handlePause(stateMachine);
        }
        else if (command == "biceps_curl.resume") {
            return handleResume(stateMachine);
        }
        else if (command == "biceps_curl.stop") {
            return handleStop(stateMachine);
        }
        else if (command == "biceps_curl.emergency_stop") {
            return handleEmergencyStop(stateMachine);
        }
        else if (command == "biceps_curl.reset") {
            return handleReset(stateMachine);
        }
        else if (command == "biceps_curl.status") {
            controller_->getStateMachine().printStatus();
            return true;
        }

        statusMessage_ = "Unknown command: " + command;
        return false;
    }

    // ========== 状态查询 ==========

    /**
     * @brief 获取当前实验状态信息
     */
    ExperimentStatusInfo getStatus() const {
        std::lock_guard<std::mutex> lock(mutex_);

        ExperimentStatusInfo status;
        status.experimentName = "BicepsCurl";

        auto state = controller_->getCurrentState();
        status.currentState = controller_->getCurrentStateName();

        const auto& data = controller_->getExperimentData();
        const auto& config = controller_->getConfig();

        // 设置阶段信息
        if (state == ExperimentState::EXPERIMENT_RUNNING) {
            status.currentPhase = data.movingUp ? "Lifting" : "Lowering";
        } else if (state == ExperimentState::FREE_DRAG_MODE ||
                   state == ExperimentState::TRAJECTORY_RECORDING) {
            status.currentPhase = "FreeDrag";
        } else {
            status.currentPhase = "";
        }

        status.currentLap = data.currentLap;
        status.totalLaps = config.totalLaps;

        // 计算进度
        status.progress = calculateProgress(state, data, config);

        status.statusMessage = statusMessage_;

        // 状态标志
        status.isRunning = (state == ExperimentState::EXPERIMENT_RUNNING ||
                           state == ExperimentState::MOVING_TO_INIT ||
                           state == ExperimentState::MOVING_TO_FITTED_START);
        status.isPaused = (state == ExperimentState::EXPERIMENT_PAUSED);
        status.isCompleted = (state == ExperimentState::EXPERIMENT_COMPLETED);
        status.isError = (state == ExperimentState::ERROR_STATE);

        // 实验数据
        status.currentAngle = data.currentAngle;
        status.targetAngle = data.targetAngle;
        status.movingUp = data.movingUp;
        status.curlRadius = data.curlRadius;
        status.elbowPosition = data.elbowPosition;

        return status;
    }

    /**
     * @brief 检查是否有紧急停止请求
     */
    bool consumeEmergencyStopRequest() {
        return emergencyStopRequested_.exchange(false);
    }

    /**
     * @brief 检查实验是否处于活动状态
     */
    bool isActive() const {
        auto state = controller_->getCurrentState();
        return state != ExperimentState::IDLE &&
               state != ExperimentState::ERROR_STATE &&
               state != ExperimentState::EXPERIMENT_COMPLETED;
    }

    /**
     * @brief 获取状态消息
     */
    std::string getStatusMessage() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return statusMessage_;
    }

    /**
     * @brief 获取Controller指针
     */
    std::shared_ptr<BicepsCurlExperimentController> getController() {
        return controller_;
    }

private:
    void initializeCommands() {
        commands_ = getCommandDefinitions();
    }

    bool handleStart(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::START)) {
            sm.handleEvent(ExperimentEvent::START);
            statusMessage_ = "Workflow started, moving to initial position";
            return true;
        }
        statusMessage_ = "Cannot start: invalid state";
        return false;
    }

    bool handleFreeDrag(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::ENTER_FREE_DRAG)) {
            sm.handleEvent(ExperimentEvent::ENTER_FREE_DRAG);
            statusMessage_ = "Entered free drag mode";
            return true;
        }
        else if (sm.canHandleEvent(ExperimentEvent::EXIT_FREE_DRAG)) {
            sm.handleEvent(ExperimentEvent::EXIT_FREE_DRAG);
            statusMessage_ = "Exited free drag mode";
            return true;
        }
        statusMessage_ = "Cannot toggle free drag: invalid state";
        return false;
    }

    bool handleRecord(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::START_RECORDING)) {
            sm.handleEvent(ExperimentEvent::START_RECORDING);
            statusMessage_ = "Recording started";
            return true;
        }
        else if (sm.canHandleEvent(ExperimentEvent::STOP_RECORDING)) {
            sm.handleEvent(ExperimentEvent::STOP_RECORDING);
            // sm.handleEvent(ExperimentEvent::EXIT_FREE_DRAG);
            // sm.handleEvent(ExperimentEvent::FITTING_DONE);
            statusMessage_ = "Recording stopped, exit free drag";
            return true;
        }
        statusMessage_ = "Cannot toggle recording: invalid state";
        return false;
    }

    bool handleToFitStart(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::FITTING_DONE)) {
          sm.handleEvent(ExperimentEvent::FITTING_DONE);
          statusMessage_ = "Moving to fitted experiment start position";
          return true;
        }
        statusMessage_ = "Cannot toggle recording: invalid state";
        return false;
      }

    bool handleStartExperiment(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::START_EXPERIMENT)) {
            sm.handleEvent(ExperimentEvent::START_EXPERIMENT);
            statusMessage_ = "Experiment started";
            return true;
        }
        statusMessage_ = "Cannot start experiment: invalid state (need to complete trajectory fitting first)";
        return false;
    }

    bool handlePause(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::PAUSE_EXPERIMENT)) {
            sm.handleEvent(ExperimentEvent::PAUSE_EXPERIMENT);
            statusMessage_ = "Experiment paused";
            return true;
        }
        statusMessage_ = "Cannot pause: not in running state";
        return false;
    }

    bool handleResume(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::RESUME_EXPERIMENT)) {
            sm.handleEvent(ExperimentEvent::RESUME_EXPERIMENT);
            statusMessage_ = "Experiment resumed";
            return true;
        }
        statusMessage_ = "Cannot resume: not paused";
        return false;
    }

    bool handleStop(BicepsCurlStateMachine& sm) {
        if (sm.canHandleEvent(ExperimentEvent::STOP_EXPERIMENT)) {
            sm.handleEvent(ExperimentEvent::STOP_EXPERIMENT);
            statusMessage_ = "Experiment stopped";
            return true;
        }
        statusMessage_ = "Cannot stop: no active experiment";
        return false;
    }

    bool handleEmergencyStop(BicepsCurlStateMachine& sm) {
        emergencyStopRequested_ = true;
        sm.handleEvent(ExperimentEvent::ERROR_OCCURRED);
        statusMessage_ = "EMERGENCY STOP ACTIVATED";
        return true;
    }

    bool handleReset(BicepsCurlStateMachine& sm) {
        sm.handleEvent(ExperimentEvent::RESET);
        emergencyStopRequested_ = false;
        statusMessage_ = "Reset to initial state";
        return true;
    }

    double calculateProgress(ExperimentState state,
                            const ExperimentData& data,
                            const ExperimentConfig& config) const {
        if (state == ExperimentState::IDLE) {
            return 0.0;
        }

        if (state == ExperimentState::EXPERIMENT_COMPLETED) {
            return 1.0;
        }

        if (state == ExperimentState::EXPERIMENT_RUNNING ||
            state == ExperimentState::EXPERIMENT_PAUSED) {
            if (config.totalLaps <= 0) return 0.0;

            // 基础进度：完成的圈数
            double lapProgress = static_cast<double>(data.currentLap) / config.totalLaps;

            // 当前圈内的进度
            double angleRange = data.endAngle - data.startAngle;
            if (angleRange > 0.001) {
                double currentProgress = std::abs(data.currentAngle - data.startAngle) / angleRange;
                // 上行是半圈，下行是半圈
                double halfLapProgress = currentProgress * 0.5;
                if (!data.movingUp) {
                    halfLapProgress = 0.5 + (1.0 - currentProgress) * 0.5;
                }
                lapProgress += halfLapProgress / config.totalLaps;
            }

            return std::min(1.0, lapProgress);
        }

        // 其他状态返回估计进度
        switch (state) {
            case ExperimentState::MOVING_TO_INIT:
                return 0.05;
            case ExperimentState::WAIT_FOR_FREE_DRAG:
                return 0.1;
            case ExperimentState::FREE_DRAG_MODE:
            case ExperimentState::TRAJECTORY_RECORDING:
                return 0.15;
            case ExperimentState::TRAJECTORY_RECORDED:
            case ExperimentState::FITTING_TRAJECTORY:
                return 0.2;
            case ExperimentState::MOVING_TO_FITTED_START:
                return 0.25;
            case ExperimentState::WAIT_FOR_EXPERIMENT:
                return 0.3;
            default:
                return 0.0;
        }
    }

private:
    std::shared_ptr<BicepsCurlExperimentController> controller_;
    mutable std::mutex mutex_;

    std::atomic<bool> emergencyStopRequested_;
    std::string statusMessage_;

    std::vector<RosCommand> commands_;
};