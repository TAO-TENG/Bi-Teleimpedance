// multi_robot_status_manager.hpp
#pragma once

#include <QObject>
#include <QString>
#include <QMap>
#include <QJsonDocument>
#include <QJsonObject>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Dense>

/**
 * @brief 单个机器人的实验状态
 */
struct RobotExperimentStatus {
    QString robotName;
    QString state = "UNKNOWN";
    int currentLap = 0;
    int totalLaps = 0;
    int trajectoryPoints = 0;
    double currentAngle = 0.0;
    QString phase = "Unknown";
    QString error = "";
    bool isConnected = false;
    qint64 lastUpdateTime = 0;

    static RobotExperimentStatus fromJson(const QString& robotName, const QString& jsonStr) {
        RobotExperimentStatus status;
        status.robotName = robotName;
        status.lastUpdateTime = QDateTime::currentMSecsSinceEpoch();
        status.isConnected = true;

        QJsonDocument doc = QJsonDocument::fromJson(jsonStr.toUtf8());
        if (doc.isObject()) {
            QJsonObject obj = doc.object();
            status.state = obj["state"].toString("UNKNOWN");
            status.currentLap = obj["current_lap"].toInt(0);
            status.totalLaps = obj["total_laps"].toInt(0);
            status.trajectoryPoints = obj["trajectory_points"].toInt(0);
            status.currentAngle = obj["current_angle"].toDouble(0.0);
            status.phase = obj["phase"].toString("Unknown");
            status.error = obj["error"].toString("");
        } else {
            // 简单字符串状态
            status.state = jsonStr;
        }
        return status;
    }
};

/**
 * @brief 多机器人状态管理器
 */
class MultiRobotStatusManager : public QObject {
    Q_OBJECT

public:
    explicit MultiRobotStatusManager(rclcpp::Node::SharedPtr node, QObject* parent = nullptr)
        : QObject(parent), node_(node) {}

    /**
     * @brief 添加要监控的机器人
     * @param robotName 机器人名称（如 "left_arm", "right_arm"）
     */
    void addRobot(const QString& robotName) {
        if (robots_.contains(robotName)) return;

        RobotConnection conn;
        conn.name = robotName;

        // 订阅实验状态 - 话题格式: /<robot_name>/experiment_status
        std::string statusTopic = "/" + robotName.toStdString() + "/experiment_status";
        conn.statusSub = node_->create_subscription<std_msgs::msg::String>(
            statusTopic, 10,
            [this, robotName](const std_msgs::msg::String::SharedPtr msg) {
                auto status = RobotExperimentStatus::fromJson(robotName, QString::fromStdString(msg->data));
                currentStatus_[robotName] = status;
                emit robotStatusUpdated(robotName, status);
            });

        // 订阅力矩命令（用于显示）- 话题格式: /<robot_name>/torque_command
        std::string torqueTopic = "/" + robotName.toStdString() + "/torque_command";
        conn.torqueSub = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
            torqueTopic, 10,
            [this, robotName](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
                if (msg->data.size() >= 7) {
                    Eigen::MatrixXd matrix(7, 1);
                    for (int i = 0; i < 7; ++i) {
                        matrix(i, 0) = msg->data[i];
                    }
                    emit robotTorqueUpdated(robotName, matrix);
                }
            });

        robots_[robotName] = conn;
        currentStatus_[robotName] = RobotExperimentStatus();
        currentStatus_[robotName].robotName = robotName;

        RCLCPP_INFO(node_->get_logger(), "Added robot: %s", robotName.toStdString().c_str());
    }

    /**
     * @brief 获取所有机器人名称
     */
    QStringList getRobotNames() const {
        return robots_.keys();
    }

    /**
     * @brief 获取指定机器人的状态
     */
    RobotExperimentStatus getStatus(const QString& robotName) const {
        return currentStatus_.value(robotName, RobotExperimentStatus());
    }

    /**
     * @brief 获取所有机器人的状态
     */
    QMap<QString, RobotExperimentStatus> getAllStatus() const {
        return currentStatus_;
    }

    /**
     * @brief 检查所有机器人是否都处于指定状态
     */
    bool allRobotsInState(const QString& state) const {
        for (const auto& status : currentStatus_) {
            if (status.state != state) return false;
        }
        return true;
    }

    /**
     * @brief 获取"综合"状态（用于按钮启用/禁用）
     * 如果所有机器人状态相同，返回该状态；否则返回 "MIXED"
     */
    QString getAggregatedState() const {
        if (currentStatus_.isEmpty()) return "UNKNOWN";

        QString firstState = currentStatus_.first().state;
        for (const auto& status : currentStatus_) {
            if (status.state != firstState) return "MIXED";
        }
        return firstState;
    }

signals:
    void robotStatusUpdated(const QString& robotName, const RobotExperimentStatus& status);
    void robotTorqueUpdated(const QString& robotName, const Eigen::MatrixXd& torque);
    void robotDisconnected(const QString& robotName);

private:
    struct RobotConnection {
        QString name;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr statusSub;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr torqueSub;
    };

    rclcpp::Node::SharedPtr node_;
    QMap<QString, RobotConnection> robots_;
    QMap<QString, RobotExperimentStatus> currentStatus_;
};