// ros_qt_window.h - 广播控制版本（修复版）

#ifndef ROS_QT_WINDOW_H
#define ROS_QT_WINDOW_H

#include <QWidget>
#include <QPushButton>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QTextEdit>
#include <QProgressBar>
#include <QTimer>
#include <QTabWidget>
#include <QGroupBox>
#include <QComboBox>
#include <QMessageBox>
#include <QDateTime>
#include <QSpinBox>
#include <QFrame>
#include <QJsonDocument>
#include <QJsonObject>
#include <QScrollArea>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <Eigen/Dense>

#include <map>
#include <set>
#include <vector>
#include <string>

#include "biceps_curl/biceps_curl_ros_interface.hpp"

// ========== 数据结构定义 ==========

struct ExperimentInfo {
    std::string name;
    std::string commandPrefix;
    std::vector<RosCommand> commands;
};

struct RobotStatus {
    QString name;
    QString experimentState = "UNKNOWN";
    int currentLap = 0;
    int totalLaps = 0;
    int trajectoryPoints = 0;
    double currentAngle = 0.0;
    QString phase = "Unknown";
    QString errorMessage;
    bool isActive = false;
    bool hasError = false;
    QDateTime lastUpdateTime;
    Eigen::Matrix<double, 7, 1> torqueCommand;

    RobotStatus() {
        torqueCommand.setZero();
    }

    bool isStale(int timeoutMs = 3000) const {
        if (!lastUpdateTime.isValid()) return true;
        return lastUpdateTime.msecsTo(QDateTime::currentDateTime()) > timeoutMs;
    }
};

// ========== 单个机器人状态卡片 ==========

class RobotStatusCard : public QFrame {
    Q_OBJECT

public:
    explicit RobotStatusCard(const QString& robotName, QWidget* parent = nullptr);
    void updateStatus(const RobotStatus& status);
    QString getRobotName() const { return robotName_; }

private:
    void setupUi();
    int getPhaseForState(const QString& state);

private:
    QString robotName_;

    QFrame* statusIndicator_;
    QLabel* robotNameLabel_;
    QLabel* stateLabel_;
    QLabel* lapLabel_;
    QProgressBar* progressBar_;
    QLabel* phaseLabel_;
    QLabel* errorLabel_;
    QFrame* errorFrame_;

    QLabel* phaseIndicators_[6];
};

// ========== 主窗口类 ==========

class RosQtWindow : public QWidget {
    Q_OBJECT

public:
    explicit RosQtWindow(QWidget* parent = nullptr, rclcpp::Node::SharedPtr node = nullptr);
    ~RosQtWindow();

signals:
    void experimentStatusUpdated(const QString& robotName, const QString& status);
    void updateMatrixDisplay(const QString& robot, const Eigen::MatrixXd& matrix);
    void robotDiscovered(const QString& robotName);
    void robotLost(const QString& robotName);

private slots:
    // 基础控制
    void onButtonClicked();
    void onButtonClicked_Waypoint();
    void onButtonClicked_variable_impedance();
    void onButtonClicked_externalControl();
    void checkRosStatus();

    // 实验控制
    void onExperimentSelected(int index);
    void onExperimentCommandClicked();
    void onExperimentStatusReceived(const QString& robotName, const QString& status);
    void onUpdateMatrixDisplay(const QString& robot, const Eigen::MatrixXd& matrix);

    // 机器人管理
    void onRobotDiscovered(const QString& robotName);
    void onRobotLost(const QString& robotName);

    // 定时器
    void checkRobotHeartbeat();
    void discoverRobots();

private:
    // UI 创建函数
    void setupUi();
    void createBasicControlTab();
    void createExperimentTab();
    void createExperimentPanel(QWidget* parent);
    void createExperimentButtons(QVBoxLayout* layout, const std::vector<RosCommand>& commands);
    void createRobotInterface(const QString& robotName);  // 修复：只有1个参数
    void createPhaseProgressBar(QVBoxLayout* layout);
    void createStateMachineView(QVBoxLayout* layout);
    void createExperimentInfoPanel(QVBoxLayout* layout);
    void createDynamicActionPanel(QVBoxLayout* layout);
    void createRobotStatusPanel(QVBoxLayout* layout);
    void createGlobalStatusPanel(QVBoxLayout* layout);
    void createExperimentControlPanel(QVBoxLayout* layout);  // 添加缺失的声明
    void createLogPanel(QVBoxLayout* layout);

    // 机器人管理函数
    void initializeRobotsFromParameter();
    void createRobotSubscriptions(const QString& robotName);
    void removeRobotInterface(const QString& robotName);
    void updateRobotStatusDisplay();
    bool isRobotActive(const QString& robotName) const;
    std::vector<QString> getActiveRobots() const;
    int getActiveRobotCount() const;

    // 状态更新函数
    void parseAndUpdateStatus(const QString& robotName, const QString& jsonStatus);
    void updateGlobalState();
    void updateStateVisualization(const QString& currentState);
    void updateAvailableActions(const QString& currentState);
    void updateButtonStates();
    void updatePhaseProgress();

    // 全局状态判断
    QString determineGlobalState() const;
    bool allRobotsInState(const QString& state) const;
    bool anyRobotInState(const QString& state) const;
    bool anyRobotHasError() const;

    // 命令发送
    void sendExperimentCommand(const std::string& command, bool requireConfirm);
    void sendBroadcastCommand(const QString& command, bool requireConfirm = false);

    // 工具函数
    int getPhaseForState(const QString& state);
    QString adjustColor(const QString& hexColor, int amount);
    void logMessage(const QString& message, const QString& level = "INFO");

private:
    // ROS
    rclcpp::Node::SharedPtr node_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr experiment_cmd_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr experiment_status_sub_;
    std::map<QString, rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr> subscribers_;
    std::map<QString, rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr> torque_subscribers_;
    std::map<QString, rclcpp::Subscription<std_msgs::msg::String>::SharedPtr> status_subscribers_;

    // 机器人状态管理
    std::map<QString, RobotStatus> robotStatuses_;
    std::set<QString> configuredRobots_;
    std::set<QString> discoveredRobots_;

    // UI - 主结构
    QVBoxLayout* mainLayout_;
    QTabWidget* tabWidget_;
    QTabWidget* mainTabWidget_;  // 添加缺失的成员变量

    // UI - 基础控制
    QPushButton* button_;
    QPushButton* button_waypoint;
    QPushButton* start_variable_impedance;
    QPushButton* start_external_control;
    QTimer* timer_;
    QTimer* rosCheckTimer_;  // 添加缺失的定时器
    std::map<QString, QLineEdit*> displays_;
    std::map<QString, QLineEdit*> torqueDisplays_;
    QVBoxLayout* torqueDisplaysLayout_;

    // UI - 实验控制
    QComboBox* experimentSelector_;
    QLabel* experimentStateLabel_;
    QLabel* experimentPhaseLabel_;
    QLabel* experimentLapLabel_;
    QProgressBar* experimentProgress_;
    QTextEdit* experimentLog_;
    QGroupBox* experimentButtonsGroup_;
    std::map<std::string, QPushButton*> experimentButtons_;
    std::vector<ExperimentInfo> experimentInfos_;
    int currentExperimentIndex_;

    // UI - 机器人状态卡片
    QVBoxLayout* robotCardsLayout_;
    std::map<QString, RobotStatusCard*> robotStatusCards_;

    // UI - 全局状态
    QLabel* activeRobotCountLabel_;
    QLabel* globalStateLabel_;
    QFrame* globalStatusFrame_;
    QFrame* globalErrorFrame_;
    QLabel* globalErrorLabel_;

    // 阶段进度
    QLabel* phaseProgressLabels_[6];
    QFrame* phaseConnectors_[5];

    // 状态机视图
    std::map<std::string, QLabel*> stateLabels_;
    QLabel* currentStateIndicator_;

    // 实验信息
    QSpinBox* totalLapsSpinBox_;
    QLabel* trajectoryPointsLabel_;
    QLabel* currentAngleLabel_;
    QLabel* targetAngleLabel_;

    // 动态按钮
    QVBoxLayout* dynamicButtonsLayout_;

    // 错误显示
    QFrame* errorMessageFrame_;
    QLabel* errorMessageLabel_;

    // 定时器
    QTimer* heartbeatTimer_;
    QTimer* discoveryTimer_;
    QTimer* statusUpdateTimer_;

    // 常量
    static constexpr int ROBOT_TIMEOUT_MS = 3000;
    static constexpr int HEARTBEAT_CHECK_INTERVAL_MS = 1000;
    static constexpr int DISCOVERY_INTERVAL_MS = 5000;
    bool isUpdatingUI_ = false;

};

#endif // ROS_QT_WINDOW_H