// biceps_curl_experiment_controller.hpp
#ifndef BICEPS_CURL_EXPERIMENT_CONTROLLER_HPP
#define BICEPS_CURL_EXPERIMENT_CONTROLLER_HPP

#include "../biceps_curl/biceps_curl_state_machine.hpp"
#include <memory>
#include <cmath>
#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>
#include "robot_kit/key_detect.h"

// Forward declarations - adjust according to your actual headers
// class Cartesian_Trajectory;
#include "robot_kit/mpic_trajectory.h"  // 添加完整头文件
#include "imp/variable_imp.h"  // 添加完整头文件

enum class ImpedanceAlgorithm;
class Pose;

/**
 * @brief Biceps curl experiment controller
 *        Integrates state machine with actual control logic
 */
class BicepsCurlExperimentController : public KeyListener {
public:
  double bais_force = 0.0;

private:
  int lastKeyValue_ = -1;
  std::mutex keyMutex_;
  bool hasNewKey_ = false;
  bool fitted_flag = false;
  bool synFittedData_ = false;
  bool syned = false;
  std::string VIC_algo_name_ = "";
  double curl_vel;

public:
  // KeyListener
  void onKeyPress(int key) override {
    std::lock_guard<std::mutex> lock(keyMutex_);
    lastKeyValue_ = key;
    hasNewKey_ = true;
    handleKeyPress(static_cast<char>(key));
  }


  /**
* @brief Update logic for MOVING_TO_FITTED_START state
*/
  Eigen::Vector3d getCircelVector() {
    return currentTargetVector_;
  }

  double getCircelRedais() {
    const auto& data = stateMachine_.getData();
    return data.curlRadius;
  }

    /**
     * @brief Constructor
     * @param adpt_imp Variable impedance controller pointer
     * @param controlRate Control loop rate in Hz
     */
    BicepsCurlExperimentController(
        std::shared_ptr<VariableImpedance<6>> adpt_imp,
        double controlRate)
        : adpt_imp_(adpt_imp)
        , controlRate_(controlRate)
        , controlPeriod_(1.0 / controlRate)
        , currentTime_(0.0)
    {
        // Set state change callback
        stateMachine_.setStateCallback(
            [this](ExperimentState oldState, ExperimentState newState) {
                onStateChanged(oldState, newState);
            });

        // Set error callback
        stateMachine_.setErrorCallback(
            [this](const std::string& error) {
                std::cerr << "[ExperimentController] Error: " << error << std::endl;
            });

        // Initialize poses
        initialPose_.setIdentity();
        fittedStartPose_.setIdentity();
        currentTargetPose_.setIdentity();
        currentOrientation_.setIdentity();
    }


/**
 * @brief Load configuration from ROS2 node parameters
 * @param node ROS2 node pointer for parameter access
 * @return true if loading was successful
 */
bool loadConfigFromNode(rclcpp::Node* node) {
    try {
        auto& expConfig = stateMachine_.getConfig();

        // 声明并获取运动参数
        node->declare_parameter("motion.target_velocity", 0.2);
        node->declare_parameter("motion.total_laps", 3);
        node->declare_parameter("motion.transition_time", 0.5);
        node->declare_parameter("motion.position_threshold", 0.01);
        node->declare_parameter("motion.bais_force", 0.0);


        node->get_parameter("motion.target_velocity", expConfig.targetVelocity);
        node->get_parameter("motion.total_laps", expConfig.totalLaps);
        node->get_parameter("motion.transition_time", expConfig.transitionTime);
        node->get_parameter("motion.position_threshold", expConfig.positionThreshold);
        node->get_parameter("motion.bais_force", bais_force);

        // 声明并获取录制参数
        node->declare_parameter("recording.min_recording_duration", 1.0);
        node->declare_parameter("recording.min_recording_points", 1000);

        node->get_parameter("recording.min_recording_duration", expConfig.minRecordingDuration);
        node->get_parameter("recording.min_recording_points", expConfig.minRecordingPoints);

        std::cout << "[Controller] Configuration loaded from ROS2 parameters" << std::endl;
        std::cout << "  Initial position: " << expConfig.initialPosition.transpose() << std::endl;
        std::cout << "  Target velocity: " << expConfig.targetVelocity << " m/s" << std::endl;
        std::cout << "  transition_time: " << expConfig.transitionTime << std::endl;
        std::cout << "  positionThreshold: " << expConfig.positionThreshold << std::endl;
        std::cout << "  Total laps: " << expConfig.totalLaps << std::endl;

        return true;

    } catch (const rclcpp::exceptions::ParameterAlreadyDeclaredException& e) {
        // 参数已声明，尝试直接获取
        std::cerr << "[Controller] Parameter already declared: " << e.what() << std::endl;
      return false;
    } catch (const std::exception& e) {
        std::cerr << "[Controller] Error loading config from node: " << e.what() << std::endl;
        return false;
    }
}


    /**
     * @brief Set initial pose for the robot
     */
    void setInitialPose(const Eigen::Matrix4d& pose) {
        initialPose_ = pose;
        auto& expConfig = stateMachine_.getConfig();
        expConfig.initialPosition = initialPose_.block<3,1>(0, 3);
        expConfig.initialOrientation = initialPose_.block<3,3>(0, 0);
    }

    /**
     * @brief Set Cartesian trajectory generator pointer
     */
    void setTrajectoryGenerator(Cartesian_Trajectory* ct) {
        CT_ = ct;
    }

    /**
     * @brief Handle key press events
     * @param key Pressed key character
     */
    void handleKeyPress(char key) {
        switch (key) {
            case 's':
            case 'S':
                // Start workflow or start experiment
                if (stateMachine_.canHandleEvent(ExperimentEvent::START)) {
                    stateMachine_.handleEvent(ExperimentEvent::START);
                } else if (stateMachine_.canHandleEvent(ExperimentEvent::START_EXPERIMENT)) {
                    stateMachine_.handleEvent(ExperimentEvent::START_EXPERIMENT);
                }
                break;

            case 'f':
            case 'F':
                // Enter or exit free drag mode
                if (stateMachine_.canHandleEvent(ExperimentEvent::ENTER_FREE_DRAG)) {
                    stateMachine_.handleEvent(ExperimentEvent::ENTER_FREE_DRAG);
                } else if (stateMachine_.canHandleEvent(ExperimentEvent::EXIT_FREE_DRAG)) {
                    stateMachine_.handleEvent(ExperimentEvent::EXIT_FREE_DRAG);
                }
                break;

            case 'r':
            case 'R':
                // Start or stop recording
                if (stateMachine_.canHandleEvent(ExperimentEvent::START_RECORDING)) {
                    stateMachine_.handleEvent(ExperimentEvent::START_RECORDING);
                } else if (stateMachine_.canHandleEvent(ExperimentEvent::STOP_RECORDING)) {
                    stateMachine_.handleEvent(ExperimentEvent::STOP_RECORDING);
                }
                break;

            case 'p':
            case 'P':
                // Pause or resume experiment
                if (stateMachine_.canHandleEvent(ExperimentEvent::PAUSE_EXPERIMENT)) {
                    stateMachine_.handleEvent(ExperimentEvent::PAUSE_EXPERIMENT);
                } else if (stateMachine_.canHandleEvent(ExperimentEvent::RESUME_EXPERIMENT)) {
                    stateMachine_.handleEvent(ExperimentEvent::RESUME_EXPERIMENT);
                }
                break;

            case 'q':
            case 'Q':
                // Stop experiment
                if (stateMachine_.canHandleEvent(ExperimentEvent::STOP_EXPERIMENT)) {
                    stateMachine_.handleEvent(ExperimentEvent::STOP_EXPERIMENT);
                }
                break;

            case 'x':
            case 'X':
                // Reset state machine
                stateMachine_.handleEvent(ExperimentEvent::RESET);
                break;

            case 'i':
            case 'I':
                // Print status information
                stateMachine_.printStatus();
                break;

            default:
                break;
        }
    }

    /**
     * @brief Update function called every control cycle
     * @param currentTcpPose Current TCP pose (4x4 matrix)
     * @param currentTcpVel Current TCP velocity (6x1 vector)
     * @param trajectoryCompleted Flag indicating if trajectory tracking is complete
     */
    void update(const Eigen::Matrix4d& currentTcpPose,
                const Eigen::Matrix<double, 6, 1>& currentTcpVel,
                bool trajectoryCompleted = false) {

        // Update internal time
        currentTime_ += controlPeriod_;

        // Store current pose for orientation reference
        currentOrientation_ = currentTcpPose.block<3,3>(0, 0);

        ExperimentState state = stateMachine_.getCurrentState();

        switch (state) {
            case ExperimentState::MOVING_TO_INIT:
                updateMovingToInit(trajectoryCompleted);
                break;

            case ExperimentState::TRAJECTORY_RECORDING:
                updateTrajectoryRecording(currentTcpPose);
                break;

            case ExperimentState::TRAJECTORY_RECORDED:
                  updateTrajectoryRecorded(trajectoryCompleted);
                  break;

            case ExperimentState::FITTING_TRAJECTORY:
                  if (!fitted_flag || !syned) updateFittingTrajectory();
                break;

            case ExperimentState::MOVING_TO_FITTED_START:
                updateMovingToFittedStart(trajectoryCompleted);
                break;

            case ExperimentState::EXPERIMENT_RUNNING:
                updateExperimentRunning(currentTcpPose, currentTcpVel);
                break;

            default:
                break;
        }
    }

    /**
     * @brief Get current experiment state
     */
    ExperimentState getCurrentState() const {
        return stateMachine_.getCurrentState();
    }

    /**
     * @brief Get current state name string
     */
    std::string getCurrentStateName() const {
        return BicepsCurlStateMachine::getStateName(stateMachine_.getCurrentState());
    }

    /**
     * @brief Get experiment data
     */
    const ExperimentData& getExperimentData() const {
        return stateMachine_.getData();
    }

    /**
     * @brief Get experiment configuration
     */
    ExperimentConfig& getConfig() {
        return stateMachine_.getConfig();
    }

    const ExperimentConfig& getConfig() const {
        return stateMachine_.getConfig();
    }

    /**
     * @brief Get state machine reference
     */
    BicepsCurlStateMachine& getStateMachine() {
        return stateMachine_;
    }

    /**
     * @brief Get fitting result
     */
    const CircleFitResult& getFitResult() const {
        return fitResult_;
    }

    /**
     * @brief Get current target pose for trajectory following
     */
    const Eigen::Matrix4d& getCurrentTargetPose() const {
        return currentTargetPose_;
    }

    /**
     * @brief Get fitted start pose
     */
    const Eigen::Matrix4d& getFittedStartPose() const {
        return fittedStartPose_;
    }

    /**
     * @brief Check if controller is in an active running state
     */
    bool isRunning() const {
        auto state = stateMachine_.getCurrentState();
        return state != ExperimentState::IDLE &&
               state != ExperimentState::ERROR_STATE &&
               state != ExperimentState::EXPERIMENT_COMPLETED;
    }

    /**
     * @brief Check if in free drag mode (including recording states)
     */
    bool isInFreeDragMode() const {
        auto state = stateMachine_.getCurrentState();
        return state == ExperimentState::FREE_DRAG_MODE ||
               state == ExperimentState::TRAJECTORY_RECORDING;
    }

    /**
     * @brief Check if trajectory tracking is needed
     */
    bool needsTrajectoryTracking() const {
        auto state = stateMachine_.getCurrentState();
        return state == ExperimentState::MOVING_TO_INIT ||
          state == ExperimentState::MOVING_TO_FITTED_START ||
          state == ExperimentState::TRAJECTORY_RECORDED;
    }

    /**
     * @brief Check if experiment is actively running
     */
    bool isExperimentActive() const {
        return stateMachine_.getCurrentState() == ExperimentState::EXPERIMENT_RUNNING;
    }

    /**
     * @brief Get target velocity for current state
     */
    Eigen::Matrix<double, 6, 1> getTargetVelocity() const {
        Eigen::Matrix<double, 6, 1> vel = Eigen::Matrix<double, 6, 1>::Zero();

        if (stateMachine_.getCurrentState() == ExperimentState::EXPERIMENT_RUNNING && transitionPeriod_ < 1) {
            const auto& data = stateMachine_.getData();
            // double speed = stateMachine_.getConfig().targetVelocity;
          double speed = curl_vel * data.curlRadius;

            // Compute tangential direction on circle
            double angle = data.currentAngle;
            Eigen::Vector3d tangent = -std::sin(angle) * data.circleAxisU +
                                       std::cos(angle) * data.circleAxisV;

            if (!data.movingUp) {
                tangent = -tangent;
            }

            vel.head<3>() = speed * tangent;
        }

        return vel;
    }

    /**
     * @brief Trigger trajectory setup for MOVING_TO_INIT state
     *        Should be called externally to setup trajectory
     */
    bool shouldSetupInitTrajectory() const {
        return setupInitTrajectoryFlag_;
    }

    void clearSetupInitTrajectoryFlag() {
        setupInitTrajectoryFlag_ = false;
    }

    /**
   * @brief Trigger trajectory setup for MOVING_TO_FITTED_START state
   */
    bool shouldTrajectoryRecorded() const {
      return setupTrajectoryRecordedFlag_;
    }

    void clearSetupTrajectoryRecorded() {
      setupTrajectoryRecordedFlag_ = false;
    }

    bool shouldSetupSynFittedData() const {
      return synFittedData_;
    }

    void clearSetupSynFittedData() {
      synFittedData_ = false;
    }

    /**
     * @brief Trigger trajectory setup for MOVING_TO_FITTED_START state
     */
    bool shouldSetupFittedStartTrajectory() const {
        return setupFittedStartTrajectoryFlag_;
    }

    void clearSetupFittedStartTrajectoryFlag() {
        setupFittedStartTrajectoryFlag_ = false;
    }


  void synFitDate(std::vector<double> otherFitDate) {
    fitResult_.center.x = (fitResult_.center.x + otherFitDate[0])/2.0;
    fitResult_.center.y = (fitResult_.center.y - otherFitDate[1])/2.0;
    fitResult_.center.z = (fitResult_.center.z + otherFitDate[2])/2.0;
    fitResult_.radius = (fitResult_.radius + otherFitDate[3])/2.0;
  }

  std::vector<double>  getthieFitDate() {
    return thieFitDate;
  }

  void setVariableMode(std::string VIC_algo_name) {
    VIC_algo_name_ = VIC_algo_name;
  }


private:
    BicepsCurlStateMachine stateMachine_;
    CircleFitResult fitResult_;
    std::vector<double> thieFitDate;

    std::shared_ptr<VariableImpedance<6>> adpt_imp_;
    Cartesian_Trajectory* CT_ = nullptr;

    double controlRate_;
    double controlPeriod_;
    double transitionPeriod_=0;
    double currentTime_;

    // !!!!!!!!!!
    Eigen::Matrix4d initialPose_;
    Eigen::Matrix4d fittedStartPose_;
    Eigen::Matrix4d currentTargetPose_;
    Eigen::Vector3d currentTargetVector_;
    Eigen::Matrix3d currentOrientation_;

    // Recording timestamp reference
    double recordingStartTime_ = 0.0;

    // Trajectory setup flags
    bool setupInitTrajectoryFlag_ = false;
    bool setupFittedStartTrajectoryFlag_ = false;
    bool setupTrajectoryRecordedFlag_ = false;

    /**
     * @brief Callback for state changes
     */
    void onStateChanged(ExperimentState oldState, ExperimentState newState) {
        switch (newState) {
            case ExperimentState::MOVING_TO_INIT:
                setupMoveToInit();
                break;

            case ExperimentState::FREE_DRAG_MODE:
                setupFreeDragMode();
                break;

            case ExperimentState::TRAJECTORY_RECORDING:
                setupTrajectoryRecording();
                break;

            case ExperimentState::TRAJECTORY_RECORDED:
                setupTrajectoryRecorded();
              break;

            case ExperimentState::MOVING_TO_FITTED_START:
                setupMoveToFittedStart();
                break;

            case ExperimentState::EXPERIMENT_RUNNING:
                if (oldState == ExperimentState::WAIT_FOR_EXPERIMENT) {
                    setupExperimentRunning();
                }
                // If resuming from pause, don't reset parameters
                break;

            case ExperimentState::WAIT_FOR_FREE_DRAG:
                // Switch back to constant impedance when exiting free drag without recording
                if (oldState == ExperimentState::FREE_DRAG_MODE) {
                    // adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
                }
                break;

            default:
                break;
        }
    }

    /**
     * @brief Setup for moving to initial position
     */
    void setupMoveToInit() {
        // Switch to trajectory tracking mode with constant impedance
        adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);

        // Set flag to indicate external trajectory setup needed
        setupInitTrajectoryFlag_ = true;
        std::cout << "[Controller] Setup: Moving to initial position" << std::endl;
    }

    /**
     * @brief Setup for free drag mode
     */
    void setupFreeDragMode() {
        // Switch to free drag algorithm with low stiffness
        adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::FREE_DRAG);

        // Apply free drag impedance parameters
        // const auto& config = stateMachine_.getConfig();
        // adpt_imp_->setStiffness(config.freeDragStiffness);
        // adpt_imp_->setDamping(config.freeDragDamping);

        std::cout << "[Controller] Setup: Free drag mode enabled" << std::endl;
    }

    /**
     * @brief Setup for trajectory recording
     */
    void setupTrajectoryRecording() {
        stateMachine_.clearTrajectory();
        recordingStartTime_ = currentTime_;
        fitted_flag = false;

        std::cout << "[Controller] Setup: Trajectory recording started" << std::endl;
    }

    void setupTrajectoryRecorded() {
        adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
        setupTrajectoryRecordedFlag_ = true;
        std::cout << "[Controller] Setup: Trajectory recorded impedance" << std::endl;
      }


    /**
     * @brief Setup for moving to fitted start position
     */
    void setupMoveToFittedStart() {
        // Switch back to constant impedance for trajectory tracking
        // adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::ADAPTIVE);
        // adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::TELE_LEADER_CONSTANT);
        adpt_imp_->switchAlgorithm(VIC_algo_name_);

        // Compute fitted start pose
        computeFittedStartPose();

        // Set flag to indicate external trajectory setup needed
        setupFittedStartTrajectoryFlag_ = true;

        std::cout << "[Controller] Setup: Moving to fitted start position" << std::endl;
    }

    /**
     * @brief Setup for experiment running
     */
    void setupExperimentRunning() {
        // Switch to adaptive impedance for experiment
        // adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::ADAPTIVE);

        // Apply experiment impedance parameters
        // const auto& config = stateMachine_.getConfig();
        // adpt_imp_->setStiffness(config.experimentStiffness);
        // adpt_imp_->setDamping(config.experimentDamping);

        // Initialize trajectory phase
        auto& data = stateMachine_.getData();
        data.currentAngle = data.startAngle;
        data.targetAngle = data.startAngle;
        data.movingUp = false;
        data.currentLap = -1;

        // Compute initial target pose
        computeCircularTargetPose(data.startAngle);

        std::cout << "[Controller] Setup: Experiment started" << std::endl;
    }

    /**
     * @brief Update logic for MOVING_TO_INIT state
     */
    void updateMovingToInit(bool trajectoryCompleted) {
        if (trajectoryCompleted) {
            stateMachine_.handleEvent(ExperimentEvent::REACHED_INIT);
        }
    }

    /**
     * @brief Update logic for TRAJECTORY_RECORDING state
     */
    void updateTrajectoryRecording(const Eigen::Matrix4d& currentTcpPose) {
        double timestamp = currentTime_ - recordingStartTime_;

        // Extract position from pose matrix
        Eigen::Vector3d pos = currentTcpPose.block<3,1>(0, 3);

        // Add point to state machine
        stateMachine_.addTrajectoryPoint(pos.x(), pos.y(), pos.z(), timestamp);
    }

    void updateTrajectoryRecorded(bool trajectoryCompleted) {
        if (trajectoryCompleted) {
          stateMachine_.handleEvent(ExperimentEvent::EXIT_FREE_DRAG);
        }
    }

    /**
     * @brief Update logic for FITTING_TRAJECTORY state
     */
    void updateFittingTrajectory() {

        // Check if enough data was recorded
        if (!stateMachine_.hasEnoughTrajectoryData()) {
            std::cerr << "[Controller] Fitting failed: Not enough trajectory data" << std::endl;
            stateMachine_.handleEvent(ExperimentEvent::FITTING_FAILED);
            return;
        }
        // Perform circle fitting


        if (!fitted_flag) {
          bool success = performCircleFitting();
          if (success && fitResult_.isValid) {
            // Store results in state machine data
            auto& data = stateMachine_.getData();
            // data.elbowPosition = fitResult_.center;
            data.elbowPosition << fitResult_.center.x, fitResult_.center.y, fitResult_.center.z;
            data.curlRadius = fitResult_.radius;
            // data.planeNormal = fitResult_.normal;
            data.planeNormal << fitResult_.normal.x, fitResult_.normal.y, fitResult_.normal.z;
            data.fittingValid = true;

            thieFitDate.push_back(fitResult_.center.x);
            thieFitDate.push_back(fitResult_.center.y);
            thieFitDate.push_back(fitResult_.center.z);
            thieFitDate.push_back(fitResult_.radius);

            // Compute angle range from recorded trajectory
            computeAngleRange();

            std::cout << "[Controller] Fitting successful!" << std::endl;
            std::cout << "  Elbow position: " << data.elbowPosition.transpose() << std::endl;
            std::cout << "  Curl radius: " << data.curlRadius << " m" << std::endl;
            std::cout << "  Plane normal: " << data.planeNormal.transpose() << std::endl;
            std::cout << "  Angle range: [" << data.startAngle * 180.0 / M_PI
                      << ", " << data.endAngle * 180.0 / M_PI << "] deg" << std::endl;
            // stateMachine_.handleEvent(ExperimentEvent::FITTING_DONE);
            synFittedData_ = true;
          } else {
            auto& data = stateMachine_.getData();
            std::cout << "[Controller] Fitting Failed!" << std::endl;
            std::cout << "  Elbow position: " << data.elbowPosition.transpose() << std::endl;
            std::cout << "  Curl radius: " << data.curlRadius << " m" << std::endl;
            std::cout << "  Plane normal: " << data.planeNormal.transpose() << std::endl;
            std::cout << "  Angle range: [" << data.startAngle * 180.0 / M_PI
                    << ", " << data.endAngle * 180.0 / M_PI << "] deg" << std::endl;
            std::cerr << "[Controller] Fitting failed: Invalid result" << std::endl;
            stateMachine_.handleEvent(ExperimentEvent::FITTING_FAILED);
          }
        }

      if (fitted_flag && !synFittedData_ && fitResult_.isValid) {


        auto& data = stateMachine_.getData();
        // data.elbowPosition = fitResult_.center;
        data.elbowPosition << fitResult_.center.x, fitResult_.center.y, fitResult_.center.z;
        data.curlRadius = fitResult_.radius;
        // data.planeNormal = fitResult_.normal;
        // data.planeNormal << fitResult_.normal.x, fitResult_.normal.y, fitResult_.normal.z;
        // data.fittingValid = true;

        std::cout << "[Controller] syn fitted Data" << std::endl;
        std::cout << "  syn Elbow position: " << data.elbowPosition.transpose() << std::endl;
        std::cout << "  syn Curl radius: " << data.curlRadius << " m" << std::endl;

          syned = true;
      }

      fitted_flag = true;
    }

    /**
     * @brief Update logic for MOVING_TO_FITTED_START state
     */
    void updateMovingToFittedStart(bool trajectoryCompleted) {
        if (trajectoryCompleted) {
            stateMachine_.handleEvent(ExperimentEvent::REACHED_FITTED_START);
        }
    }

    /**
     * @brief Update logic for EXPERIMENT_RUNNING state
     */
    void updateExperimentRunning(const Eigen::Matrix4d& currentTcpPose,
                                  const Eigen::Matrix<double, 6, 1>& currentTcpVel) {
        const auto& config = stateMachine_.getConfig();
        auto& data = stateMachine_.getData();

        // Compute angular velocity based on target linear velocity and radius
        double angularVelocity = config.targetVelocity / data.curlRadius;

        double K_vel = 5.0;
          if (std::abs(data.targetAngle - data.startAngle) * K_vel + 0.1 < angularVelocity) {
            angularVelocity = std::abs(data.targetAngle - data.startAngle) * K_vel + 0.1;
          }

          if (std::abs(data.targetAngle - data.endAngle) * K_vel + 0.1 < angularVelocity) {
            angularVelocity = std::abs(data.targetAngle - data.endAngle) * K_vel + 0.1;
          }

          curl_vel = angularVelocity;

        // Update target angle based on direction
        if (data.movingUp) {
            data.targetAngle += angularVelocity * controlPeriod_;

            // Check if reached end of upward motion
          if (data.targetAngle >= data.endAngle && transitionPeriod_ <= config.transitionTime / controlPeriod_) {
            data.targetAngle = data.endAngle;
            angularVelocity = 0;
            transitionPeriod_++;
          }

            if (data.targetAngle >= data.endAngle && transitionPeriod_ > config.transitionTime/ controlPeriod_) {
                data.targetAngle = data.endAngle;
                data.movingUp = false;
                transitionPeriod_ = 0;
                std::cout << "[Controller] Direction changed: DOWN" << std::endl;
            }
        } else {
            data.targetAngle -= angularVelocity * controlPeriod_;

            if (data.targetAngle <= data.startAngle && transitionPeriod_ <= config.transitionTime / controlPeriod_) {
              data.targetAngle = data.startAngle;
              angularVelocity = 0;
              transitionPeriod_++;
            }

            // Check if reached end of downward motion (one lap completed)
            if (data.targetAngle <= data.startAngle && transitionPeriod_ > config.transitionTime / controlPeriod_) {
                data.targetAngle = data.startAngle;
                data.movingUp = true;
                transitionPeriod_ = 0;
                data.currentLap++;
                std::cout << "[Controller] Lap " << data.currentLap << "/"
                          << config.totalLaps << " completed" << std::endl;

                // Check if all laps completed
                if (data.currentLap >= config.totalLaps) {
                    stateMachine_.handleEvent(ExperimentEvent::ALL_LAPS_COMPLETED);
                    return;
                } else {
                    stateMachine_.handleEvent(ExperimentEvent::LAP_COMPLETED);
                }
            }
        }

        // Update current angle (could also be computed from actual position)
        data.currentAngle = data.targetAngle;

        // Compute target pose on circular trajectory
        computeCircularTargetPose(data.targetAngle);
    }

    /**
     * @brief Perform circle fitting on recorded trajectory
     * @return true if fitting was successful
     */
    bool performCircleFitting() {
        const auto& trajectory = stateMachine_.getData().recordedTrajectory;

        if (trajectory.size() < 500) {
            fitResult_.isValid = false;
            return false;
        }

        // Convert trajectory points to Eigen matrix
        Eigen::MatrixXd points(3, trajectory.size());
        for (size_t i = 0; i < trajectory.size(); ++i) {
            points.col(i) = trajectory[i].toEigen();
        }

        // Step 1: Fit plane using SVD
        Eigen::Vector3d centroid = points.rowwise().mean();
        Eigen::MatrixXd centered = points.colwise() - centroid;

        Eigen::JacobiSVD<Eigen::MatrixXd> svd(centered, Eigen::ComputeFullU);
        Eigen::Vector3d planeNormal = svd.matrixU().col(2);  // Smallest singular value

        // Ensure consistent normal direction (pointing "up" or towards positive Y)
        if (planeNormal.y() < 0) {
            planeNormal = -planeNormal;
        }

        // Step 2: Project points onto plane
        Eigen::MatrixXd projected = centered - planeNormal * (planeNormal.transpose() * centered);

        // Step 3: Create 2D coordinate system in plane
        Eigen::Vector3d u, v;
        if (std::abs(planeNormal.x()) < 0.9) {
            u = Eigen::Vector3d::UnitX().cross(planeNormal).normalized();
        } else {
            u = Eigen::Vector3d::UnitY().cross(planeNormal).normalized();
        }
        v = planeNormal.cross(u);

        // Step 4: Convert to 2D coordinates
        Eigen::MatrixXd points2D(2, trajectory.size());
        for (size_t i = 0; i < trajectory.size(); ++i) {
            points2D(0, i) = projected.col(i).dot(u);
            points2D(1, i) = projected.col(i).dot(v);
        }

        // Step 5: Fit circle in 2D using algebraic method
        // Solve: A * [a, b, c]^T = d where circle is x^2 + y^2 + ax + by + c = 0
        Eigen::MatrixXd A(trajectory.size(), 3);
        Eigen::VectorXd d(trajectory.size());

        for (size_t i = 0; i < trajectory.size(); ++i) {
            double x = points2D(0, i);
            double y = points2D(1, i);
            A(i, 0) = x;
            A(i, 1) = y;
            A(i, 2) = 1.0;
            d(i) = -(x * x + y * y);
        }

        // Solve least squares
        Eigen::Vector3d params = A.colPivHouseholderQr().solve(d);

        // Extract circle parameters
        double cx2D = -params(0) / 2.0;
        double cy2D = -params(1) / 2.0;
        double radius = std::sqrt(cx2D * cx2D + cy2D * cy2D - params(2));

        // Validate result
        if (std::isnan(radius) || radius < 0.05 || radius > 1.0) {
            fitResult_.isValid = false;
            return false;
        }

        // Convert center back to 3D
        Eigen::Vector3d center3D = centroid + cx2D * u + cy2D * v;

        // Compute fit error (RMSE)
        double totalError = 0.0;
        for (size_t i = 0; i < trajectory.size(); ++i) {
            double dist = (trajectory[i].toEigen() - center3D).norm();
            double error = dist - radius;
            totalError += error * error;
        }
        double rmse = std::sqrt(totalError / trajectory.size());

        // Store results
        fitResult_.center = Point3D(center3D.x(), center3D.y(), center3D.z());
        fitResult_.radius = radius;
        fitResult_.normal = Point3D(planeNormal.x(), planeNormal.y(), planeNormal.z());
        fitResult_.fitError = rmse;
        fitResult_.isValid = (rmse < 0.10);  // Accept if RMSE < 2cm

        // Store coordinate axes
        auto& data = stateMachine_.getData();
        data.circleAxisU = u;
        data.circleAxisV = v;

        return fitResult_.isValid;
    }

    /**
     * @brief Compute angle range from recorded trajectory
     */
    void computeAngleRange() {
        auto& data = stateMachine_.getData();
        const auto& trajectory = data.recordedTrajectory;

        if (trajectory.size() < 2) {
            data.startAngle = 0.0;
            data.endAngle = M_PI / 2.0;
            return;
        }

        // Get first and last points
        Eigen::Vector3d firstPoint = trajectory.front().toEigen();
        Eigen::Vector3d lastPoint = trajectory.back().toEigen();

        // Compute vectors from center to points
        Eigen::Vector3d toFirst = firstPoint - data.elbowPosition;
        Eigen::Vector3d toLast = lastPoint - data.elbowPosition;

        // Project onto plane (remove normal component)
        toFirst -= data.planeNormal * toFirst.dot(data.planeNormal);
        toLast -= data.planeNormal * toLast.dot(data.planeNormal);

        // Normalize
        toFirst.normalize();
        toLast.normalize();

        // Define first point direction as reference (angle = 0)
        // data.circleAxisU = toFirst;
        // data.circleAxisV = data.planeNormal.cross(data.circleAxisU);

        // fix circleAxisU V
        data.circleAxisU << 0.0, 0.0, -1.0;
        data.circleAxisV << -1.0, 0.0, 0.0;

        // Compute angle of last point
        double endAngle = std::atan2(toLast.dot(data.circleAxisV), toLast.dot(data.circleAxisU));



      // // Ensure positive angle
      // if (endAngle < 0) {
      //   endAngle += 2.0 * M_PI;
      // }
      //
      // // For biceps curl, typically endAngle should be less than pi
      // // If it's greater, the user might have recorded in reverse
      // if (endAngle > M_PI) {
      //   endAngle = 2.0 * M_PI - endAngle;
      //   // Reverse the V axis
      //   data.circleAxisV = -data.circleAxisV;
      // }

        // fix data.endAngle
      // data.startAngle = 0.0;
      // data.endAngle = endAngle;
        data.startAngle = 40.0 / 180.0 * M_PI;
        data.endAngle = 140.0 / 180.0 * M_PI;

        std::cout << "[Controller] Computed angle range: [0, "
                  << endAngle * 180.0 / M_PI << "] degrees" << std::endl;

      std::cout << "[Controller] Computed circleAxisU" << data.circleAxisU << std::endl;
      std::cout << "[Controller] Computed circleAxisV" << data.circleAxisV << std::endl;

    }

    /**
     * @brief Compute fitted start pose
     */
    void computeFittedStartPose() {
        const auto& data = stateMachine_.getData();

        // Compute start position on circle
        Eigen::Vector3d startPos = data.elbowPosition +
            data.curlRadius * (std::cos(data.startAngle) * data.circleAxisU +
                               std::sin(data.startAngle) * data.circleAxisV);

        // Build pose matrix (keep current orientation)
        fittedStartPose_.setIdentity();
        fittedStartPose_.block<3,3>(0, 0) = initialPose_.block<3,3>(0, 0);
        fittedStartPose_.block<3,1>(0, 3) = startPos;
    }

    /**
     * @brief Compute target pose on circular trajectory
     * @param angle Current angle on the arc (radians)
     */
    void computeCircularTargetPose(double angle) {
        const auto& data = stateMachine_.getData();

        // Compute position on circle
        Eigen::Vector3d targetPos = data.elbowPosition +
            data.curlRadius * (std::cos(angle) * data.circleAxisU +
                               std::sin(angle) * data.circleAxisV);

        // Build pose matrix
        currentTargetPose_.setIdentity();
        currentTargetPose_.block<3,3>(0, 0) = initialPose_.block<3,3>(0, 0);
        currentTargetPose_.block<3,1>(0, 3) = targetPos;
        currentTargetVector_ = (data.elbowPosition - targetPos).normalized();
    }
};

#endif // BICEPS_CURL_EXPERIMENT_CONTROLLER_HPP