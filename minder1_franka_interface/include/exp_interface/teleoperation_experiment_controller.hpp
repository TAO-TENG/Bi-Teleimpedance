// include/exp_interface/teleoperation_experiment_controller.hpp
#pragma once

#include <memory>
#include <mutex>
#include <map>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include "robot_kit/key_detect.h"
#include "robot_kit/mpic_trajectory.h"
#include "imp/variable_imp.h"

/**
 * @brief 遥操作实验状态
 */
enum class TeleoperationState {
    IDLE,                    // 空闲
    MOVING_TO_INIT,          // 移动到初始位置
    WAIT_FOR_START,          // 等待开始
    TELEOPERATION_RUNNING,   // 遥操作运行中
    TELEOPERATION_PAUSED,    // 遥操作暂停
    EXPERIMENT_COMPLETED,    // 实验完成
    ERROR_STATE              // 错误状态
};

/**
 * @brief 遥操作实验事件
 */
enum class TeleoperationEvent {
    START,
    REACHED_INIT,
    START_TELEOPERATION,
    PAUSE,
    RESUME,
    STOP,
    RESET,
    ERROR
};

/**
 * @brief 遥操作实验配置
 */
struct TeleoperationConfig {
    Eigen::Vector3d initialPosition = Eigen::Vector3d(0.5, 0.0, 0.3);
    Eigen::Matrix3d initialOrientation = Eigen::Matrix3d::Identity();
    double positionThreshold = 0.01;
};

/**
 * @brief 遥操作实验数据
 */
struct TeleoperationData {
    double experimentDuration = 0.0;
    bool isRunning = false;
};

/**
 * @brief 同构双臂遥操作实验控制器
 */
class TeleoperationExperimentController : public KeyListener {
public:
    TeleoperationExperimentController(
        std::shared_ptr<VariableImpedance<6>> adpt_imp,
        double controlRate)
        : adpt_imp_(adpt_imp)
        , controlRate_(controlRate)
        , controlPeriod_(1.0 / controlRate)
        , currentTime_(0.0)
        , currentState_(TeleoperationState::IDLE)
    {
        initialPose_.setIdentity();
    }

    // 移除 override，因为 KeyListener 的析构函数可能不是虚函数
    ~TeleoperationExperimentController() = default;

    void onKeyPress(int key) override {
        std::lock_guard<std::mutex> lock(keyMutex_);
        handleKeyPress(static_cast<char>(key));
    }

    bool loadConfigFromNode(rclcpp::Node* node) {
        if (!node) return false;

        try {
            // 声明并获取参数
            if (!node->has_parameter("teleoperation.position_threshold")) {
                node->declare_parameter("teleoperation.position_threshold", 0.01);
            }
            node->get_parameter("teleoperation.position_threshold", config_.positionThreshold);

            RCLCPP_INFO(node->get_logger(),
                "[TeleoperationController] Config loaded, threshold=%.3f",
                config_.positionThreshold);
            return true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(node->get_logger(), "Error loading config: %s", e.what());
            return false;
        }
    }

    void setInitialPose(const Eigen::Matrix4d& pose) {
        initialPose_ = pose;
        config_.initialPosition = pose.block<3,1>(0, 3);
        config_.initialOrientation = pose.block<3,3>(0, 0);
    }

    void setTrajectoryGenerator(Cartesian_Trajectory* ct) {
        CT_ = ct;
    }

    void setVariableMode(const std::string& mode) {
        VIC_algo_name_ = mode;
    }

    void handleKeyPress(char key) {
        switch (key) {
            case 's': case 'S':
                if (currentState_ == TeleoperationState::IDLE) {
                    handleEvent(TeleoperationEvent::START);
                } else if (currentState_ == TeleoperationState::WAIT_FOR_START) {
                    handleEvent(TeleoperationEvent::START_TELEOPERATION);
                }
                break;
            case 'p': case 'P':
                if (currentState_ == TeleoperationState::TELEOPERATION_RUNNING) {
                    handleEvent(TeleoperationEvent::PAUSE);
                } else if (currentState_ == TeleoperationState::TELEOPERATION_PAUSED) {
                    handleEvent(TeleoperationEvent::RESUME);
                }
                break;
            case 'q': case 'Q':
                handleEvent(TeleoperationEvent::STOP);
                break;
            case 'x': case 'X':
                handleEvent(TeleoperationEvent::RESET);
                break;
            case 'i': case 'I':
                printStatus();
                break;
            default:
                break;
        }
    }

    void update(const Eigen::Matrix4d& /*currentTcpPose*/,
                const Eigen::Matrix<double, 6, 1>& /*currentTcpVel*/,
                bool trajectoryCompleted = false) {
        currentTime_ += controlPeriod_;

        switch (currentState_) {
            case TeleoperationState::MOVING_TO_INIT:
                if (trajectoryCompleted) {
                    handleEvent(TeleoperationEvent::REACHED_INIT);
                }
                break;
            case TeleoperationState::TELEOPERATION_RUNNING:
                data_.experimentDuration += controlPeriod_;
                break;
            default:
                break;
        }
    }

    void handleEvent(TeleoperationEvent event) {
        TeleoperationState oldState = currentState_;

        switch (event) {
            case TeleoperationEvent::START:
                if (currentState_ == TeleoperationState::IDLE) {
                    currentState_ = TeleoperationState::MOVING_TO_INIT;
                    onStateChanged(oldState, currentState_);
                }
                break;
            case TeleoperationEvent::REACHED_INIT:
                if (currentState_ == TeleoperationState::MOVING_TO_INIT) {
                    currentState_ = TeleoperationState::WAIT_FOR_START;
                    onStateChanged(oldState, currentState_);
                }
                break;
            case TeleoperationEvent::START_TELEOPERATION:
                if (currentState_ == TeleoperationState::WAIT_FOR_START) {
                    currentState_ = TeleoperationState::TELEOPERATION_RUNNING;
                    data_.isRunning = true;
                    onStateChanged(oldState, currentState_);
                }
                break;
            case TeleoperationEvent::PAUSE:
                if (currentState_ == TeleoperationState::TELEOPERATION_RUNNING) {
                    currentState_ = TeleoperationState::TELEOPERATION_PAUSED;
                    data_.isRunning = false;
                    onStateChanged(oldState, currentState_);
                }
                break;
            case TeleoperationEvent::RESUME:
                if (currentState_ == TeleoperationState::TELEOPERATION_PAUSED) {
                    currentState_ = TeleoperationState::TELEOPERATION_RUNNING;
                    data_.isRunning = true;
                    onStateChanged(oldState, currentState_);
                }
                break;
            case TeleoperationEvent::STOP:
                currentState_ = TeleoperationState::EXPERIMENT_COMPLETED;
                data_.isRunning = false;
                onStateChanged(oldState, currentState_);
                break;
            case TeleoperationEvent::RESET:
                currentState_ = TeleoperationState::IDLE;
                data_ = TeleoperationData();
                currentTime_ = 0.0;
                setupInitTrajectoryFlag_ = false;
                onStateChanged(oldState, currentState_);
                break;
            case TeleoperationEvent::ERROR:
                currentState_ = TeleoperationState::ERROR_STATE;
                data_.isRunning = false;
                onStateChanged(oldState, currentState_);
                break;
        }
    }

    // ========== Getters ==========
    TeleoperationState getCurrentState() const { return currentState_; }

    std::string getCurrentStateName() const {
        return getStateName(currentState_);
    }

    const TeleoperationData& getData() const { return data_; }
    TeleoperationConfig& getConfig() { return config_; }
    const Eigen::Matrix4d& getInitialPose() const { return initialPose_; }

    bool isRunning() const {
        return currentState_ != TeleoperationState::IDLE &&
               currentState_ != TeleoperationState::ERROR_STATE &&
               currentState_ != TeleoperationState::EXPERIMENT_COMPLETED;
    }

    bool isTeleoperationActive() const {
        return currentState_ == TeleoperationState::TELEOPERATION_RUNNING;
    }

    bool needsTrajectoryTracking() const {
        return currentState_ == TeleoperationState::MOVING_TO_INIT;
    }

    bool shouldSetupInitTrajectory() const { return setupInitTrajectoryFlag_; }
    void clearSetupInitTrajectoryFlag() { setupInitTrajectoryFlag_ = false; }

    void printStatus() const {
        std::cout << "\n===== Teleoperation Status =====" << std::endl;
        std::cout << "State: " << getCurrentStateName() << std::endl;
        std::cout << "Duration: " << data_.experimentDuration << " s" << std::endl;
        std::cout << "================================\n" << std::endl;
    }

private:
    void onStateChanged(TeleoperationState oldState, TeleoperationState newState) {
        std::cout << "[Teleoperation] State: " << getStateName(oldState)
                  << " -> " << getStateName(newState) << std::endl;

        if (!adpt_imp_) return;

        switch (newState) {
            case TeleoperationState::MOVING_TO_INIT:
                adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
                setupInitTrajectoryFlag_ = true;
                break;
            case TeleoperationState::WAIT_FOR_START:
                adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
                break;
            case TeleoperationState::TELEOPERATION_RUNNING:
                adpt_imp_->switchAlgorithm(VIC_algo_name_);
                std::cout << "[Teleoperation] Switched to " << VIC_algo_name_ << std::endl;
                break;
            default:
                break;
        }
    }

    static std::string getStateName(TeleoperationState state) {
        static const std::map<TeleoperationState, std::string> names = {
            {TeleoperationState::IDLE, "IDLE"},
            {TeleoperationState::MOVING_TO_INIT, "MOVING_TO_INIT"},
            {TeleoperationState::WAIT_FOR_START, "WAIT_FOR_START"},
            {TeleoperationState::TELEOPERATION_RUNNING, "TELEOPERATION_RUNNING"},
            {TeleoperationState::TELEOPERATION_PAUSED, "TELEOPERATION_PAUSED"},
            {TeleoperationState::EXPERIMENT_COMPLETED, "EXPERIMENT_COMPLETED"},
            {TeleoperationState::ERROR_STATE, "ERROR_STATE"}
        };
        auto it = names.find(state);
        return it != names.end() ? it->second : "UNKNOWN";
    }

private:
    std::shared_ptr<VariableImpedance<6>> adpt_imp_;
    Cartesian_Trajectory* CT_ = nullptr;

    double controlRate_;
    double controlPeriod_;
    double currentTime_;

    TeleoperationState currentState_;
    TeleoperationConfig config_;
    TeleoperationData data_;

    Eigen::Matrix4d initialPose_;
    std::string VIC_algo_name_ = "constant";

    std::mutex keyMutex_;
    bool setupInitTrajectoryFlag_ = false;
};