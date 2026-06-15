// gripper_controller.hpp

#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/move.hpp>
#include <atomic>
#include <string>
#include <mutex>
#include "robot_kit/key_detect.h"

namespace minder1_franka_interface {

using Grasp = franka_msgs::action::Grasp;
using Move = franka_msgs::action::Move;
using GoalHandleGrasp = rclcpp_action::ClientGoalHandle<Grasp>;
using GoalHandleMove = rclcpp_action::ClientGoalHandle<Move>;

class GripperController : public KeyListener {
public:
    struct Config {
        double grasp_force = 30.0;
        double speed = 0.3;
        double open_width = 0.08;
        double close_width = 0.0;
        double epsilon_inner = 0.03;
        double epsilon_outer = 0.03;
        double timeout_sec = 3.0;  // 超时时间
    };


    GripperController(rclcpp::Node* node,
                      KeyManager* key_manager,
                      const std::string& arm_id,
                      const std::string& grasp_action_ns,
                      const std::string& move_action_ns = "")
        : node_(node),
          key_manager_(key_manager),
          arm_id_(arm_id),
          is_grasping_(false),
          is_busy_(false),
          enabled_(false),
          servers_ready_(false),
          goal_pending_(false) {

        if (arm_id_.find("left") != std::string::npos) {
            hand_name_ = "left";
            trigger_key_ = 'l';
        } else if (arm_id_.find("right") != std::string::npos) {
            hand_name_ = "right";
            trigger_key_ = 'r';
        } else {
            hand_name_ = "unknown";
            trigger_key_ = 'g';
            RCLCPP_WARN(node_->get_logger(),
                        "[GripperController] Cannot determine hand from arm_id '%s', using 'g' key",
                        arm_id_.c_str());
        }

        // 推导 move action namespace
        std::string move_ns = move_action_ns;
        if (move_ns.empty()) {
            const std::string suffix = "/grasp";
            if (grasp_action_ns.size() > suffix.size() &&
                grasp_action_ns.substr(grasp_action_ns.size() - suffix.size()) == suffix) {
                move_ns = grasp_action_ns.substr(0, grasp_action_ns.size() - suffix.size()) + "/move";
            } else {
                move_ns = grasp_action_ns;
                auto pos = move_ns.rfind("grasp");
                if (pos != std::string::npos) {
                    move_ns.replace(pos, 5, "move");
                } else {
                    move_ns = grasp_action_ns + "_move";
                }
            }
        }

        grasp_client_ = rclcpp_action::create_client<Grasp>(
            node_->get_node_base_interface(),
            node_->get_node_graph_interface(),
            node_->get_node_logging_interface(),
            node_->get_node_waitables_interface(),
            grasp_action_ns);

        move_client_ = rclcpp_action::create_client<Move>(
            node_->get_node_base_interface(),
            node_->get_node_graph_interface(),
            node_->get_node_logging_interface(),
            node_->get_node_waitables_interface(),
            move_ns);

        RCLCPP_INFO(node_->get_logger(),
                    "[GripperController] Initialized for %s hand, trigger key: '%c'",
                    hand_name_.c_str(), trigger_key_);
        RCLCPP_INFO(node_->get_logger(),
                    "[GripperController] Grasp: %s, Move: %s",
                    grasp_action_ns.c_str(), move_ns.c_str());
    }

    ~GripperController() override {
        if (timeout_timer_) {
            timeout_timer_->cancel();
        }
    }

    bool initFromParam(const std::string& ee_type) {
        RCLCPP_INFO(node_->get_logger(), "[GripperController] end_effector_type: %s", ee_type.c_str());

        if (ee_type == "franka_gripper") {
            enable();
            return true;
        } else {
            RCLCPP_INFO(node_->get_logger(),
                        "[GripperController] Not a franka_gripper, gripper control disabled");
            return false;
        }
    }

    void enable() {
        if (enabled_) {
            return;
        }

        if (key_manager_) {
            key_manager_->addListener(this);
            RCLCPP_INFO(node_->get_logger(),
                        "[GripperController] Enabled. Press '%c' to toggle %s gripper",
                        trigger_key_, hand_name_.c_str());
        } else {
            RCLCPP_WARN(node_->get_logger(),
                        "[GripperController] No KeyManager provided, keyboard control disabled");
        }

        enabled_ = true;
        checkServersAsync();
    }

    void onKeyPress(int key) override {
        if (!enabled_) {
            return;
        }

        if (static_cast<char>(key) == trigger_key_) {
            auto now = std::chrono::steady_clock::now();
            if (now - last_key_time_ < kDebounceInterval) {
                return;
            }
            last_key_time_ = now;

            RCLCPP_INFO(node_->get_logger(), "[%s] Key '%c' pressed, toggling gripper",
                        hand_name_.c_str(), trigger_key_);
            toggle();
        }
    }

    void grasp() {
        if (!enabled_) {
            RCLCPP_WARN(node_->get_logger(), "[%s] Gripper not enabled", hand_name_.c_str());
            return;
        }
        if (is_busy_) {
            // 检查是否超时卡住
            checkAndResetIfStuck();
            if (is_busy_) {
                RCLCPP_WARN(node_->get_logger(), "[%s] Busy, ignoring grasp", hand_name_.c_str());
                return;
            }
        }
        sendGraspGoal();
    }

    void release() {
        if (!enabled_) {
            RCLCPP_WARN(node_->get_logger(), "[%s] Gripper not enabled", hand_name_.c_str());
            return;
        }
        if (is_busy_) {
            checkAndResetIfStuck();
            if (is_busy_) {
                RCLCPP_WARN(node_->get_logger(), "[%s] Busy, ignoring release", hand_name_.c_str());
                return;
            }
        }
        sendMoveGoal();
    }

    void toggle() {
        if (!enabled_) {
            RCLCPP_WARN(node_->get_logger(), "[%s] Gripper not enabled", hand_name_.c_str());
            return;
        }
        if (is_busy_) {
            checkAndResetIfStuck();
            if (is_busy_) {
                RCLCPP_WARN(node_->get_logger(), "[%s] Busy, ignoring toggle", hand_name_.c_str());
                return;
            }
        }

        RCLCPP_INFO(node_->get_logger(), "[%s] Toggling gripper (current: %s)",
                    hand_name_.c_str(), is_grasping_ ? "grasping" : "released");

        if (is_grasping_) {
            release();
        } else {
            grasp();
        }
    }

    // 强制重置状态（用于恢复卡死情况）
    void forceReset() {
        RCLCPP_WARN(node_->get_logger(), "[%s] Force resetting gripper state", hand_name_.c_str());
        cancelCurrentGoal();
        is_busy_ = false;
        goal_pending_ = false;
        if (timeout_timer_) {
            timeout_timer_->cancel();
        }
    }

    bool isEnabled() const { return enabled_; }
    bool isGrasping() const { return is_grasping_; }
    bool isBusy() const { return is_busy_; }
    bool isReady() const { return servers_ready_; }
    const std::string& handName() const { return hand_name_; }
    char triggerKey() const { return trigger_key_; }

    void setConfig(const Config& config) { config_ = config; }
    Config& config() { return config_; }

private:
    void checkServersAsync() {
        std::thread([this]() {
            bool grasp_ready = grasp_client_->wait_for_action_server(std::chrono::seconds(5));
            bool move_ready = move_client_->wait_for_action_server(std::chrono::seconds(5));

            servers_ready_ = grasp_ready && move_ready;

            if (servers_ready_) {
                RCLCPP_INFO(node_->get_logger(),
                            "[%s] Action servers ready", hand_name_.c_str());
            } else {
                RCLCPP_WARN(node_->get_logger(),
                            "[%s] Action servers not available (grasp: %s, move: %s)",
                            hand_name_.c_str(),
                            grasp_ready ? "OK" : "FAIL",
                            move_ready ? "OK" : "FAIL");
            }
        }).detach();
    }

    void checkAndResetIfStuck() {
        auto now = std::chrono::steady_clock::now();
        auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(
            now - last_goal_time_).count();

        if (elapsed > config_.timeout_sec + 1.0) {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] Detected stuck state (%.1fs), auto-resetting",
                        hand_name_.c_str(), static_cast<double>(elapsed));
            forceReset();
        }
    }

    void startTimeoutTimer() {
        if (timeout_timer_) {
            timeout_timer_->cancel();
        }

        timeout_timer_ = node_->create_wall_timer(
            std::chrono::duration<double>(config_.timeout_sec),
            [this]() {
                if (is_busy_ && goal_pending_) {
                    RCLCPP_ERROR(node_->get_logger(),
                                 "[%s] Goal timeout! Resetting state", hand_name_.c_str());
                    cancelCurrentGoal();
                    is_busy_ = false;
                    goal_pending_ = false;
                }
                timeout_timer_->cancel();
            });
    }

    void cancelCurrentGoal() {
        if (current_grasp_goal_) {
            try {
                grasp_client_->async_cancel_goal(current_grasp_goal_);
            } catch (...) {}
            current_grasp_goal_.reset();
        }
        if (current_move_goal_) {
            try {
                move_client_->async_cancel_goal(current_move_goal_);
            } catch (...) {}
            current_move_goal_.reset();
        }
    }

    void sendGraspGoal() {
        if (!grasp_client_->action_server_is_ready()) {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] Grasp server not ready, waiting...", hand_name_.c_str());
            if (!grasp_client_->wait_for_action_server(std::chrono::milliseconds(500))) {
                RCLCPP_ERROR(node_->get_logger(),
                             "[%s] Grasp action server not available", hand_name_.c_str());
                return;
            }
        }

        is_busy_ = true;
        goal_pending_ = true;
        last_goal_time_ = std::chrono::steady_clock::now();

        Grasp::Goal goal;
        goal.width = config_.close_width;
        goal.speed = config_.speed;
        goal.force = config_.grasp_force;
        goal.epsilon.inner = config_.epsilon_inner;
        goal.epsilon.outer = config_.epsilon_outer;

        auto options = rclcpp_action::Client<Grasp>::SendGoalOptions();

        options.goal_response_callback =
            [this](const GoalHandleGrasp::SharedPtr& goal_handle) {
                if (!goal_handle) {
                    RCLCPP_ERROR(node_->get_logger(),
                                 "[%s] Grasp goal REJECTED by server", hand_name_.c_str());
                    is_busy_ = false;
                    goal_pending_ = false;
                } else {
                    RCLCPP_DEBUG(node_->get_logger(),
                                 "[%s] Grasp goal accepted", hand_name_.c_str());
                    current_grasp_goal_ = goal_handle;
                }
            };

        options.result_callback =
            [this](const GoalHandleGrasp::WrappedResult& result) {
                this->onGraspResult(result);
            };

        options.feedback_callback =
            [this](GoalHandleGrasp::SharedPtr,
                   const std::shared_ptr<const Grasp::Feedback>) {
                // 收到反馈说明通信正常，重置超时
                last_goal_time_ = std::chrono::steady_clock::now();
            };

        RCLCPP_INFO(node_->get_logger(),
                    "[%s] Sending GRASP: width=%.3f, force=%.1f",
                    hand_name_.c_str(), config_.close_width, config_.grasp_force);

        auto future = grasp_client_->async_send_goal(goal, options);

        // 启动超时定时器
        startTimeoutTimer();
    }

    void sendMoveGoal() {
        if (!move_client_->action_server_is_ready()) {
            RCLCPP_WARN(node_->get_logger(),
                        "[%s] Move server not ready, waiting...", hand_name_.c_str());
            if (!move_client_->wait_for_action_server(std::chrono::milliseconds(500))) {
                RCLCPP_ERROR(node_->get_logger(),
                             "[%s] Move action server not available", hand_name_.c_str());
                return;
            }
        }

        is_busy_ = true;
        goal_pending_ = true;
        last_goal_time_ = std::chrono::steady_clock::now();

        Move::Goal goal;
        goal.width = config_.open_width;
        goal.speed = config_.speed;

        auto options = rclcpp_action::Client<Move>::SendGoalOptions();

        options.goal_response_callback =
            [this](const GoalHandleMove::SharedPtr& goal_handle) {
                if (!goal_handle) {
                    RCLCPP_ERROR(node_->get_logger(),
                                 "[%s] Move goal REJECTED by server", hand_name_.c_str());
                    is_busy_ = false;
                    goal_pending_ = false;
                } else {
                    RCLCPP_DEBUG(node_->get_logger(),
                                 "[%s] Move goal accepted", hand_name_.c_str());
                    current_move_goal_ = goal_handle;
                }
            };

        options.result_callback =
            [this](const GoalHandleMove::WrappedResult& result) {
                this->onMoveResult(result);
            };

        options.feedback_callback =
            [this](GoalHandleMove::SharedPtr,
                   const std::shared_ptr<const Move::Feedback>) {
                last_goal_time_ = std::chrono::steady_clock::now();
            };

        RCLCPP_INFO(node_->get_logger(),
                    "[%s] Sending MOVE: width=%.3f",
                    hand_name_.c_str(), config_.open_width);

        auto future = move_client_->async_send_goal(goal, options);

        startTimeoutTimer();
    }

    void onGraspResult(const GoalHandleGrasp::WrappedResult& result) {
        if (timeout_timer_) {
            timeout_timer_->cancel();
        }

        is_busy_ = false;
        goal_pending_ = false;
        current_grasp_goal_.reset();

        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(node_->get_logger(), "[%s] Grasp SUCCEEDED", hand_name_.c_str());
                is_grasping_ = true;
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_WARN(node_->get_logger(), "[%s] Grasp ABORTED (object may be grasped)",
                            hand_name_.c_str());
                is_grasping_ = true;
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(node_->get_logger(), "[%s] Grasp CANCELED", hand_name_.c_str());
                break;
            default:
                RCLCPP_ERROR(node_->get_logger(), "[%s] Grasp UNKNOWN result: %d",
                             hand_name_.c_str(), static_cast<int>(result.code));
                break;
        }
    }

    void onMoveResult(const GoalHandleMove::WrappedResult& result) {
        if (timeout_timer_) {
            timeout_timer_->cancel();
        }

        is_busy_ = false;
        goal_pending_ = false;
        current_move_goal_.reset();

        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(node_->get_logger(), "[%s] Move SUCCEEDED", hand_name_.c_str());
                is_grasping_ = false;
                break;
            case rclcpp_action::ResultCode::ABORTED:
                RCLCPP_WARN(node_->get_logger(), "[%s] Move ABORTED", hand_name_.c_str());
                is_grasping_ = false;
                break;
            case rclcpp_action::ResultCode::CANCELED:
                RCLCPP_WARN(node_->get_logger(), "[%s] Move CANCELED", hand_name_.c_str());
                break;
            default:
                RCLCPP_ERROR(node_->get_logger(), "[%s] Move UNKNOWN result: %d",
                             hand_name_.c_str(), static_cast<int>(result.code));
                is_grasping_ = false;
                break;
        }
    }

    rclcpp::Node* node_;
    KeyManager* key_manager_;
    std::string arm_id_;
    std::string hand_name_;
    char trigger_key_;

    rclcpp_action::Client<Grasp>::SharedPtr grasp_client_;
    rclcpp_action::Client<Move>::SharedPtr move_client_;
    Config config_;

    std::atomic<bool> is_grasping_;
    std::atomic<bool> is_busy_;
    std::atomic<bool> servers_ready_;
    std::atomic<bool> goal_pending_;
    bool enabled_;

    // 用于超时检测
    std::chrono::steady_clock::time_point last_goal_time_{};
    rclcpp::TimerBase::SharedPtr timeout_timer_;

    // 保存当前 goal handle 用于取消
    GoalHandleGrasp::SharedPtr current_grasp_goal_;
    GoalHandleMove::SharedPtr current_move_goal_;

    std::chrono::steady_clock::time_point last_key_time_{};
    static constexpr auto kDebounceInterval = std::chrono::milliseconds(300);
};

}  // namespace minder1_franka_interface