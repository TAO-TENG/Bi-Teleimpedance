// biceps_curl_state_machine.hpp
#ifndef BICEPS_CURL_STATE_MACHINE_HPP
#define BICEPS_CURL_STATE_MACHINE_HPP

#include <iostream>
#include <functional>
#include <map>
#include <string>
#include <chrono>
#include <memory>
#include <vector>
#include <cmath>
#include <Eigen/Dense>
#include <biceps_curl/biceps_curl_analyzer.hpp>


/**
 * @brief Experiment state enumeration
 */
enum class ExperimentState {
    IDLE,                      // Idle state, waiting to start
    MOVING_TO_INIT,            // Robot moving to initial position
    WAIT_FOR_FREE_DRAG,        // Waiting to enter free drag mode
    FREE_DRAG_MODE,            // Free drag mode, human adjusts position
    TRAJECTORY_RECORDING,      // Recording trajectory
    TRAJECTORY_RECORDED,       // Trajectory recorded, waiting to exit drag
    FITTING_TRAJECTORY,        // Fitting trajectory parameters
    MOVING_TO_FITTED_START,    // Moving to fitted start position
    WAIT_FOR_EXPERIMENT,       // Waiting to start experiment
    EXPERIMENT_RUNNING,        // Experiment in progress (human follows robot)
    EXPERIMENT_PAUSED,         // Experiment paused
    EXPERIMENT_COMPLETED,      // Experiment completed
    ERROR_STATE                // Error state
};

/**
 * @brief State machine event enumeration
 */
enum class ExperimentEvent {
    START,                    // Start experiment workflow
    REACHED_INIT,             // Reached initial position
    ENTER_FREE_DRAG,          // Enter free drag mode
    START_RECORDING,          // Start trajectory recording (key press)
    STOP_RECORDING,           // Stop trajectory recording (key press)
    EXIT_FREE_DRAG,           // Exit free drag mode
    FITTING_DONE,             // Fitting completed
    FITTING_FAILED,           // Fitting failed
    REACHED_FITTED_START,     // Reached fitted start position
    START_EXPERIMENT,         // Start experiment (key press)
    PAUSE_EXPERIMENT,         // Pause experiment
    RESUME_EXPERIMENT,        // Resume experiment
    STOP_EXPERIMENT,          // Stop experiment
    LAP_COMPLETED,            // Completed one lap
    ALL_LAPS_COMPLETED,       // All laps completed
    ERROR_OCCURRED,           // Error occurred
    RESET                     // Reset state machine
};

/**
 * @brief Experiment configuration parameters
 */
struct ExperimentConfig {
    // Motion parameters
    double targetVelocity = 0.1;        // Target motion velocity (m/s)
    int totalLaps = 5;                   // Total number of laps (round trips)
    
    // Trajectory parameters
    double transitionTime = 1.0;         // Transition time (s)
    double positionThreshold = 0.01;     // Position threshold for reaching target (m)
    
    // Recording parameters
    double minRecordingDuration = 1.0;   // Minimum recording duration (s)
    int minRecordingPoints = 1000;        // Minimum recording points

    // 初始位置 (从YAML读取)
    Eigen::Vector3d initialPosition = Eigen::Vector3d(0.4, 0.0, 0.3);  // 默认值
    Eigen::Matrix3d initialOrientation = Eigen::Matrix3d::Identity();  // 默认值

};

/**
 * @brief Experiment state data
 */
struct ExperimentData {
    // Fitting results
    Eigen::Vector3d elbowPosition = Eigen::Vector3d::Zero();
    double curlRadius = 0.0;
    Eigen::Vector3d planeNormal = Eigen::Vector3d::UnitY();
    Eigen::Vector3d circleAxisU = Eigen::Vector3d::UnitX();  // First axis in plane
    Eigen::Vector3d circleAxisV = Eigen::Vector3d::UnitZ();  // Second axis in plane
    double startAngle = 0.0;             // Start angle (rad)
    double endAngle = M_PI / 2.0;        // End angle (rad)
    
    // Experiment progress
    int currentLap = -1;
    bool movingUp = true;                // Current motion direction
    double currentAngle = 0.0;           // Current angle on the arc
    double targetAngle = 0.0;            // Target angle
    
    // Recorded trajectory
    std::vector<Point3D> recordedTrajectory;
    
    // Timestamps
    std::chrono::steady_clock::time_point stateEntryTime;
    std::chrono::steady_clock::time_point experimentStartTime;
    std::chrono::steady_clock::time_point recordingStartTime;
    
    // Error message
    std::string errorMessage;
    
    // Fitting validity flag
    bool fittingValid = false;
};

/**
 * @brief Biceps curl experiment state machine
 */
class BicepsCurlStateMachine {
public:
    using StateCallback = std::function<void(ExperimentState, ExperimentState)>;
    using ErrorCallback = std::function<void(const std::string&)>;

    BicepsCurlStateMachine() {
        initializeTransitions();
        data_.stateEntryTime = std::chrono::steady_clock::now();
    }

    /**
     * @brief Set state change callback
     */
    void setStateCallback(StateCallback callback) {
        stateCallback_ = callback;
    }

    /**
     * @brief Set error callback
     */
    void setErrorCallback(ErrorCallback callback) {
        errorCallback_ = callback;
    }

    /**
     * @brief Set experiment configuration
     */
    void setConfig(const ExperimentConfig& config) {
        config_ = config;
    }

    /**
     * @brief Get experiment configuration
     */
    ExperimentConfig& getConfig() {
        return config_;
    }

    const ExperimentConfig& getConfig() const {
        return config_;
    }

    /**
     * @brief Get current state
     */
    ExperimentState getCurrentState() const {
        return currentState_;
    }

    /**
     * @brief Get state name string
     */
    static std::string getStateName(ExperimentState state) {
        static const std::map<ExperimentState, std::string> names = {
            {ExperimentState::IDLE, "IDLE"},
            {ExperimentState::MOVING_TO_INIT, "MOVING_TO_INIT"},
            {ExperimentState::WAIT_FOR_FREE_DRAG, "WAIT_FOR_FREE_DRAG"},
            {ExperimentState::FREE_DRAG_MODE, "FREE_DRAG_MODE"},
            {ExperimentState::TRAJECTORY_RECORDING, "TRAJECTORY_RECORDING"},
            {ExperimentState::TRAJECTORY_RECORDED, "TRAJECTORY_RECORDED"},
            {ExperimentState::FITTING_TRAJECTORY, "FITTING_TRAJECTORY"},
            {ExperimentState::MOVING_TO_FITTED_START, "MOVING_TO_FITTED_START"},
            {ExperimentState::WAIT_FOR_EXPERIMENT, "WAIT_FOR_EXPERIMENT"},
            {ExperimentState::EXPERIMENT_RUNNING, "EXPERIMENT_RUNNING"},
            {ExperimentState::EXPERIMENT_PAUSED, "EXPERIMENT_PAUSED"},
            {ExperimentState::EXPERIMENT_COMPLETED, "EXPERIMENT_COMPLETED"},
            {ExperimentState::ERROR_STATE, "ERROR_STATE"}
        };
        auto it = names.find(state);
        return it != names.end() ? it->second : "UNKNOWN";
    }

    /**
     * @brief Get event name string
     */
    static std::string getEventName(ExperimentEvent event) {
        static const std::map<ExperimentEvent, std::string> names = {
            {ExperimentEvent::START, "START"},
            {ExperimentEvent::REACHED_INIT, "REACHED_INIT"},
            {ExperimentEvent::ENTER_FREE_DRAG, "ENTER_FREE_DRAG"},
            {ExperimentEvent::START_RECORDING, "START_RECORDING"},
            {ExperimentEvent::STOP_RECORDING, "STOP_RECORDING"},
            {ExperimentEvent::EXIT_FREE_DRAG, "EXIT_FREE_DRAG"},
            {ExperimentEvent::FITTING_DONE, "FITTING_DONE"},
            {ExperimentEvent::FITTING_FAILED, "FITTING_FAILED"},
            {ExperimentEvent::REACHED_FITTED_START, "REACHED_FITTED_START"},
            {ExperimentEvent::START_EXPERIMENT, "START_EXPERIMENT"},
            {ExperimentEvent::PAUSE_EXPERIMENT, "PAUSE_EXPERIMENT"},
            {ExperimentEvent::RESUME_EXPERIMENT, "RESUME_EXPERIMENT"},
            {ExperimentEvent::STOP_EXPERIMENT, "STOP_EXPERIMENT"},
            {ExperimentEvent::LAP_COMPLETED, "LAP_COMPLETED"},
            {ExperimentEvent::ALL_LAPS_COMPLETED, "ALL_LAPS_COMPLETED"},
            {ExperimentEvent::ERROR_OCCURRED, "ERROR_OCCURRED"},
            {ExperimentEvent::RESET, "RESET"}
        };
        auto it = names.find(event);
        return it != names.end() ? it->second : "UNKNOWN";
    }

    /**
     * @brief Handle event and trigger state transition
     * @return true if transition was successful
     */
    bool handleEvent(ExperimentEvent event) {
        auto key = std::make_pair(currentState_, event);
        auto it = transitions_.find(key);
        
        if (it != transitions_.end()) {
            ExperimentState oldState = currentState_;
            ExperimentState newState = it->second;
            
            std::cout << "[StateMachine] Transition: " << getStateName(oldState) 
                      << " --(" << getEventName(event) << ")--> " 
                      << getStateName(newState) << std::endl;
            
            // Exit old state
            onExitState(oldState);
            
            // Update state
            currentState_ = newState;
            data_.stateEntryTime = std::chrono::steady_clock::now();
            
            // Enter new state
            onEnterState(newState);
            
            // Invoke callback
            if (stateCallback_) {
                stateCallback_(oldState, newState);
            }
            
            return true;
        } else {
            std::cout << "[StateMachine] Invalid transition: " << getStateName(currentState_) 
                      << " --(" << getEventName(event) << ")--> ?" << std::endl;
            return false;
        }
    }

    /**
     * @brief Get experiment data reference
     */
    ExperimentData& getData() {
        return data_;
    }

    const ExperimentData& getData() const {
        return data_;
    }

    /**
     * @brief Check if a specific event can be handled in current state
     */
    bool canHandleEvent(ExperimentEvent event) const {
        auto key = std::make_pair(currentState_, event);
        return transitions_.find(key) != transitions_.end();
    }

    /**
     * @brief Get list of available events in current state
     */
    std::vector<ExperimentEvent> getAvailableEvents() const {
        std::vector<ExperimentEvent> events;
        for (const auto& pair : transitions_) {
            if (pair.first.first == currentState_) {
                events.push_back(pair.first.second);
            }
        }
        return events;
    }

    /**
     * @brief Reset state machine to initial state
     */
    void reset() {
        currentState_ = ExperimentState::IDLE;
        data_ = ExperimentData();
        data_.stateEntryTime = std::chrono::steady_clock::now();
        std::cout << "[StateMachine] Reset to IDLE state" << std::endl;
    }

    /**
     * @brief Get duration of current state in seconds
     */
    double getStateDuration() const {
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<double>(now - data_.stateEntryTime).count();
    }

    /**
     * @brief Get recording duration in seconds
     */
    double getRecordingDuration() const {
        if (currentState_ != ExperimentState::TRAJECTORY_RECORDING) {
            return 0.0;
        }
        auto now = std::chrono::steady_clock::now();
        return std::chrono::duration<double>(now - data_.recordingStartTime).count();
    }

    /**
     * @brief Add trajectory point (only valid in TRAJECTORY_RECORDING state)
     */
    void addTrajectoryPoint(double x, double y, double z, double timestamp) {
        if (currentState_ == ExperimentState::TRAJECTORY_RECORDING) {
            data_.recordedTrajectory.emplace_back(x, y, z, timestamp);
        }
    }

    /**
     * @brief Clear recorded trajectory data
     */
    void clearTrajectory() {
        data_.recordedTrajectory.clear();
    }

    /**
     * @brief Get number of recorded trajectory points
     */
    size_t getTrajectoryPointCount() const {
        return data_.recordedTrajectory.size();
    }

    /**
     * @brief Check if enough trajectory data has been recorded
     */
    bool hasEnoughTrajectoryData() const {
        double duration = 0.0;
        if (!data_.recordedTrajectory.empty()) {
            duration = data_.recordedTrajectory.back().timestamp - 
                      data_.recordedTrajectory.front().timestamp;
        }
        return data_.recordedTrajectory.size() >= static_cast<size_t>(config_.minRecordingPoints) &&
               duration >= config_.minRecordingDuration;
    }

    /**
     * @brief Set error message and trigger error state
     */
    void setError(const std::string& message) {
        data_.errorMessage = message;
        if (errorCallback_) {
            errorCallback_(message);
        }
        handleEvent(ExperimentEvent::ERROR_OCCURRED);
    }

    /**
     * @brief Print current status information
     */
    void printStatus() const {
        std::cout << "========== State Machine Status ==========" << std::endl;
        std::cout << "Current State: " << getStateName(currentState_) << std::endl;
        std::cout << "State Duration: " << getStateDuration() << " s" << std::endl;
        
        if (currentState_ == ExperimentState::TRAJECTORY_RECORDING) {
            std::cout << "Recorded Points: " << data_.recordedTrajectory.size() << std::endl;
        }
        
        if (currentState_ == ExperimentState::EXPERIMENT_RUNNING || 
            currentState_ == ExperimentState::EXPERIMENT_PAUSED) {
            std::cout << "Current Lap: " << data_.currentLap + 1 << "/" << config_.totalLaps << std::endl;
            std::cout << "Direction: " << (data_.movingUp ? "UP" : "DOWN") << std::endl;
            std::cout << "Current Angle: " << data_.currentAngle * 180.0 / M_PI << " deg" << std::endl;
        }
        
        if (data_.fittingValid) {
            std::cout << "Elbow Position: " << data_.elbowPosition.transpose() << std::endl;
            std::cout << "Curl Radius: " << data_.curlRadius << " m" << std::endl;
            std::cout << "Angle Range: [" << data_.startAngle * 180.0 / M_PI << ", " 
                      << data_.endAngle * 180.0 / M_PI << "] deg" << std::endl;
        }
        
        std::cout << "==========================================" << std::endl;
    }

private:
    ExperimentState currentState_ = ExperimentState::IDLE;
    ExperimentConfig config_;
    ExperimentData data_;
    StateCallback stateCallback_;
    ErrorCallback errorCallback_;
    
    // Transition table: (current_state, event) -> new_state
    std::map<std::pair<ExperimentState, ExperimentEvent>, ExperimentState> transitions_;

    /**
     * @brief Initialize state transition table
     */
    void initializeTransitions() {
        // IDLE state transitions
        transitions_[{ExperimentState::IDLE, ExperimentEvent::START}] = 
            ExperimentState::MOVING_TO_INIT;
        transitions_[{ExperimentState::IDLE, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // MOVING_TO_INIT state transitions
        transitions_[{ExperimentState::MOVING_TO_INIT, ExperimentEvent::REACHED_INIT}] = 
            ExperimentState::WAIT_FOR_FREE_DRAG;
        transitions_[{ExperimentState::MOVING_TO_INIT, ExperimentEvent::ERROR_OCCURRED}] = 
            ExperimentState::ERROR_STATE;
        transitions_[{ExperimentState::MOVING_TO_INIT, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // WAIT_FOR_FREE_DRAG state transitions
        transitions_[{ExperimentState::WAIT_FOR_FREE_DRAG, ExperimentEvent::ENTER_FREE_DRAG}] = 
            ExperimentState::FREE_DRAG_MODE;
        transitions_[{ExperimentState::WAIT_FOR_FREE_DRAG, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // FREE_DRAG_MODE state transitions
        transitions_[{ExperimentState::FREE_DRAG_MODE, ExperimentEvent::START_RECORDING}] = 
            ExperimentState::TRAJECTORY_RECORDING;
        transitions_[{ExperimentState::FREE_DRAG_MODE, ExperimentEvent::EXIT_FREE_DRAG}] = 
            ExperimentState::WAIT_FOR_FREE_DRAG;
        transitions_[{ExperimentState::FREE_DRAG_MODE, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // TRAJECTORY_RECORDING state transitions
        transitions_[{ExperimentState::TRAJECTORY_RECORDING, ExperimentEvent::STOP_RECORDING}] = 
            ExperimentState::TRAJECTORY_RECORDED;
        transitions_[{ExperimentState::TRAJECTORY_RECORDING, ExperimentEvent::ERROR_OCCURRED}] = 
            ExperimentState::ERROR_STATE;
        transitions_[{ExperimentState::TRAJECTORY_RECORDING, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // TRAJECTORY_RECORDED state transitions
        transitions_[{ExperimentState::TRAJECTORY_RECORDED, ExperimentEvent::EXIT_FREE_DRAG}] = 
            ExperimentState::FITTING_TRAJECTORY;
        transitions_[{ExperimentState::TRAJECTORY_RECORDED, ExperimentEvent::START_RECORDING}] = 
            ExperimentState::TRAJECTORY_RECORDING;  // Re-record
        transitions_[{ExperimentState::TRAJECTORY_RECORDED, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // FITTING_TRAJECTORY state transitions
        transitions_[{ExperimentState::FITTING_TRAJECTORY, ExperimentEvent::FITTING_DONE}] = 
            ExperimentState::MOVING_TO_FITTED_START;
        transitions_[{ExperimentState::FITTING_TRAJECTORY, ExperimentEvent::FITTING_FAILED}] =
            ExperimentState::FREE_DRAG_MODE;  // Return to free drag to re-record
        transitions_[{ExperimentState::FITTING_TRAJECTORY, ExperimentEvent::ERROR_OCCURRED}] = 
            ExperimentState::ERROR_STATE;
        transitions_[{ExperimentState::FITTING_TRAJECTORY, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // MOVING_TO_FITTED_START state transitions
        transitions_[{ExperimentState::MOVING_TO_FITTED_START, ExperimentEvent::REACHED_FITTED_START}] = 
            ExperimentState::WAIT_FOR_EXPERIMENT;
        transitions_[{ExperimentState::MOVING_TO_FITTED_START, ExperimentEvent::ERROR_OCCURRED}] = 
            ExperimentState::ERROR_STATE;
        transitions_[{ExperimentState::MOVING_TO_FITTED_START, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // WAIT_FOR_EXPERIMENT state transitions
        transitions_[{ExperimentState::WAIT_FOR_EXPERIMENT, ExperimentEvent::START_EXPERIMENT}] = 
            ExperimentState::EXPERIMENT_RUNNING;
        transitions_[{ExperimentState::WAIT_FOR_EXPERIMENT, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // EXPERIMENT_RUNNING state transitions
        transitions_[{ExperimentState::EXPERIMENT_RUNNING, ExperimentEvent::PAUSE_EXPERIMENT}] = 
            ExperimentState::EXPERIMENT_PAUSED;
        transitions_[{ExperimentState::EXPERIMENT_RUNNING, ExperimentEvent::STOP_EXPERIMENT}] = 
            ExperimentState::EXPERIMENT_COMPLETED;
        transitions_[{ExperimentState::EXPERIMENT_RUNNING, ExperimentEvent::LAP_COMPLETED}] = 
            ExperimentState::EXPERIMENT_RUNNING;  // Stay in running state
        transitions_[{ExperimentState::EXPERIMENT_RUNNING, ExperimentEvent::ALL_LAPS_COMPLETED}] = 
            ExperimentState::EXPERIMENT_COMPLETED;
        transitions_[{ExperimentState::EXPERIMENT_RUNNING, ExperimentEvent::ERROR_OCCURRED}] = 
            ExperimentState::ERROR_STATE;

        // EXPERIMENT_PAUSED state transitions
        transitions_[{ExperimentState::EXPERIMENT_PAUSED, ExperimentEvent::RESUME_EXPERIMENT}] = 
            ExperimentState::EXPERIMENT_RUNNING;
        transitions_[{ExperimentState::EXPERIMENT_PAUSED, ExperimentEvent::STOP_EXPERIMENT}] = 
            ExperimentState::EXPERIMENT_COMPLETED;
        transitions_[{ExperimentState::EXPERIMENT_PAUSED, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;

        // EXPERIMENT_COMPLETED state transitions
        transitions_[{ExperimentState::EXPERIMENT_COMPLETED, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;
        transitions_[{ExperimentState::EXPERIMENT_COMPLETED, ExperimentEvent::START}] = 
            ExperimentState::MOVING_TO_INIT;

        // ERROR_STATE state transitions
        transitions_[{ExperimentState::ERROR_STATE, ExperimentEvent::RESET}] = 
            ExperimentState::IDLE;
    }

    /**
     * @brief Called when entering a new state
     */
    void onEnterState(ExperimentState state) {
        switch (state) {
            case ExperimentState::IDLE:
                std::cout << "[StateMachine] Ready. Press 'S' to begin." << std::endl;
                break;
                
            case ExperimentState::MOVING_TO_INIT:
                std::cout << "[StateMachine] Moving robot to initial position..." << std::endl;
                break;
                
            case ExperimentState::WAIT_FOR_FREE_DRAG:
                std::cout << "[StateMachine] At initial position. Press 'F' to enter FREE_DRAG mode." << std::endl;
                break;
                
            case ExperimentState::FREE_DRAG_MODE:
                std::cout << "[StateMachine] FREE_DRAG mode active. Adjust position, then press 'R' to start recording." << std::endl;
                break;
                
            case ExperimentState::TRAJECTORY_RECORDING:
                std::cout << "[StateMachine] Recording trajectory... Press 'R' to stop." << std::endl;
                data_.recordedTrajectory.clear();
                data_.recordingStartTime = std::chrono::steady_clock::now();
                break;
                
            case ExperimentState::TRAJECTORY_RECORDED:
                std::cout << "[StateMachine] Trajectory recorded (" << data_.recordedTrajectory.size() 
                          << " points). Press 'F' to exit FREE_DRAG and fit trajectory, or 'R' to re-record." << std::endl;
                break;
                
            case ExperimentState::FITTING_TRAJECTORY:
                std::cout << "[StateMachine] Fitting trajectory parameters..." << std::endl;
                break;
                
            case ExperimentState::MOVING_TO_FITTED_START:
                std::cout << "[StateMachine] Moving to fitted start position..." << std::endl;
                break;
                
            case ExperimentState::WAIT_FOR_EXPERIMENT:
                std::cout << "[StateMachine] Ready for experiment. Press 'S' to start." << std::endl;
                // Reset experiment progress
                data_.currentLap = 0;
                data_.movingUp = true;
                data_.currentAngle = data_.startAngle;
                data_.targetAngle = data_.startAngle;
                break;
                
            case ExperimentState::EXPERIMENT_RUNNING:
                std::cout << "[StateMachine] Experiment running. Lap " << data_.currentLap + 1 
                          << "/" << config_.totalLaps << std::endl;
                if (data_.currentLap == 0 && data_.movingUp) {
                    data_.experimentStartTime = std::chrono::steady_clock::now();
                }
                break;
                
            case ExperimentState::EXPERIMENT_PAUSED:
                std::cout << "[StateMachine] Experiment paused. Press 'P' to resume or 'Q' to stop." << std::endl;
                break;
                
            case ExperimentState::EXPERIMENT_COMPLETED: {
                auto now = std::chrono::steady_clock::now();
                double totalDuration = std::chrono::duration<double>(now - data_.experimentStartTime).count();
                std::cout << "[StateMachine] Experiment completed!" << std::endl;
                std::cout << "  Total laps: " << data_.currentLap << std::endl;
                std::cout << "  Total duration: " << totalDuration << " seconds" << std::endl;
                break;
            }
                
            case ExperimentState::ERROR_STATE:
                std::cout << "[StateMachine] ERROR: " << data_.errorMessage << std::endl;
                std::cout << "  Press 'X' to reset." << std::endl;
                break;
        }
    }

    /**
     * @brief Called when exiting a state
     */
    void onExitState(ExperimentState state) {
        switch (state) {
            case ExperimentState::TRAJECTORY_RECORDING: {
                double duration = 0.0;
                if (!data_.recordedTrajectory.empty()) {
                    duration = data_.recordedTrajectory.back().timestamp - 
                              data_.recordedTrajectory.front().timestamp;
                }
                std::cout << "[StateMachine] Stopped recording. Points: " 
                          << data_.recordedTrajectory.size() 
                          << ", Duration: " << duration << " s" << std::endl;
                break;
            }
                
            case ExperimentState::EXPERIMENT_RUNNING: {
                auto now = std::chrono::steady_clock::now();
                double duration = std::chrono::duration<double>(now - data_.experimentStartTime).count();
                std::cout << "[StateMachine] Experiment session duration: " << duration << " seconds" << std::endl;
                break;
            }
                
            default:
                break;
        }
    }
};

#endif // BICEPS_CURL_STATE_MACHINE_HPP
