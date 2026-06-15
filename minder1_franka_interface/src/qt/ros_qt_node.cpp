#include "qt/ros_qt_window.h"
#include "qt/position_error_window.h"
#include "qt/force_display_window.h"
#include <QApplication>
#include <rclcpp/rclcpp.hpp>
#include <thread>
#include <csignal>

static std::atomic<bool> g_shutdown_requested{false};

void signalHandler(int signum) {
    (void)signum;
    g_shutdown_requested = true;
    rclcpp::shutdown();
}

int main(int argc, char** argv) {
    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("ros_qt_node");

    qRegisterMetaType<Eigen::MatrixXd>("Eigen::MatrixXd");

    // ========== 声明所有参数（带默认值） ==========
    // 主窗口参数
    node->declare_parameter<bool>("enable_main_window", true);
    node->declare_parameter<std::vector<std::string>>("robot_node_names", std::vector<std::string>{"franka_arm"});
    node->declare_parameter<std::string>("experiment_status_topic", "/experiment_status");
    node->declare_parameter<std::string>("experiment_command_topic", "/experiment_command");

    // 位置误差显示参数
    node->declare_parameter<bool>("enable_position_error_display", false);
    node->declare_parameter<std::vector<std::string>>("position_error_robots", std::vector<std::string>{});
    node->declare_parameter<std::string>("position_error_topic_suffix", "position_error");
    node->declare_parameter<double>("position_error_max_range", 0.1);
    node->declare_parameter<std::string>("position_error_window_title", "Position Error Display");

    // 力显示参数
    node->declare_parameter<bool>("enable_force_display", false);
    node->declare_parameter<std::vector<std::string>>("force_display_robots", std::vector<std::string>{});
    node->declare_parameter<std::string>("force_display_topic_suffix", "force_torque_ext");
    node->declare_parameter<double>("force_display_max_force", 100.0);
    node->declare_parameter<double>("force_display_max_torque", 20.0);
    node->declare_parameter<std::string>("force_display_window_title", "Force Monitor");

    // 窗口布局参数
    node->declare_parameter<std::string>("window_layout", "horizontal");  // horizontal, vertical, free
    node->declare_parameter<int>("window_spacing", 20);

    // ========== 获取参数 ==========
    bool enableMainWindow = node->get_parameter("enable_main_window").as_bool();
    bool enablePositionErrorDisplay = node->get_parameter("enable_position_error_display").as_bool();
    bool enableForceDisplay = node->get_parameter("enable_force_display").as_bool();

    auto positionErrorRobots = node->get_parameter("position_error_robots").as_string_array();
    auto positionErrorTopicSuffix = node->get_parameter("position_error_topic_suffix").as_string();
    double positionErrorMaxRange = node->get_parameter("position_error_max_range").as_double();
    auto positionErrorWindowTitle = node->get_parameter("position_error_window_title").as_string();

    auto forceDisplayRobots = node->get_parameter("force_display_robots").as_string_array();
    auto forceDisplayTopicSuffix = node->get_parameter("force_display_topic_suffix").as_string();
    double forceDisplayMaxForce = node->get_parameter("force_display_max_force").as_double();
    double forceDisplayMaxTorque = node->get_parameter("force_display_max_torque").as_double();
    auto forceDisplayWindowTitle = node->get_parameter("force_display_window_title").as_string();

    auto windowLayout = node->get_parameter("window_layout").as_string();
    int windowSpacing = node->get_parameter("window_spacing").as_int();

    // 打印配置信息
    RCLCPP_INFO(node->get_logger(), "=== Window Configuration ===");
    RCLCPP_INFO(node->get_logger(), "Main window: %s", enableMainWindow ? "enabled" : "disabled");
    RCLCPP_INFO(node->get_logger(), "Position error display: %s", enablePositionErrorDisplay ? "enabled" : "disabled");
    RCLCPP_INFO(node->get_logger(), "Force display: %s", enableForceDisplay ? "enabled" : "disabled");
    RCLCPP_INFO(node->get_logger(), "Window layout: %s", windowLayout.c_str());

    // 创建 Qt 应用程序
    QApplication app(argc, argv);
    app.setStyle("Fusion");

    // 用于追踪窗口位置
    int currentX = 50;
    int currentY = 50;

    // ========== 创建主控制窗口（可选） ==========
    std::unique_ptr<RosQtWindow> mainWindow;

    if (enableMainWindow) {
        RCLCPP_INFO(node->get_logger(), "Creating main control window...");
        mainWindow = std::make_unique<RosQtWindow>(nullptr, node);
        mainWindow->setWindowTitle("Robot Experiment Control Panel");
        mainWindow->resize(700, 800);
        mainWindow->move(currentX, currentY);
        mainWindow->show();

        if (windowLayout == "horizontal") {
            currentX += mainWindow->width() + windowSpacing;
        } else if (windowLayout == "vertical") {
            currentY += mainWindow->height() + windowSpacing;
        }
    }

    // ========== 创建位置误差显示窗口（可选） ==========
    std::unique_ptr<PositionErrorWindow> positionErrorWindow;

    if (enablePositionErrorDisplay && !positionErrorRobots.empty()) {
        RCLCPP_INFO(node->get_logger(), "Creating Position Error Display window...");
        RCLCPP_INFO(node->get_logger(), "  Robots: %zu, Max range: %.3f m",
                    positionErrorRobots.size(), positionErrorMaxRange);

        positionErrorWindow = std::make_unique<PositionErrorWindow>(nullptr, node);
        positionErrorWindow->setWindowTitle(QString::fromStdString(positionErrorWindowTitle));
        positionErrorWindow->setMaxRange(positionErrorMaxRange);

        for (const auto& robotName : positionErrorRobots) {
            QString qRobotName = QString::fromStdString(robotName);
            QString topicName = QString("/%1/%2").arg(qRobotName, QString::fromStdString(positionErrorTopicSuffix));
            positionErrorWindow->addRobot(qRobotName, topicName);
            RCLCPP_INFO(node->get_logger(), "  Added robot: %s -> %s",
                        robotName.c_str(), topicName.toStdString().c_str());
        }

        int windowWidth = 450 * static_cast<int>(positionErrorRobots.size());
        positionErrorWindow->resize(windowWidth, 700);
        positionErrorWindow->move(currentX, currentY);
        positionErrorWindow->show();

        if (windowLayout == "horizontal") {
            currentX += positionErrorWindow->width() + windowSpacing;
        } else if (windowLayout == "vertical") {
            currentY += positionErrorWindow->height() + windowSpacing;
        }
    }

    // ========== 创建力显示窗口（可选） ==========
    std::unique_ptr<ForceDisplayWindow> forceDisplayWindow;

    if (enableForceDisplay && !forceDisplayRobots.empty()) {
        RCLCPP_INFO(node->get_logger(), "Creating Force Display window...");
        RCLCPP_INFO(node->get_logger(), "  Robots: %zu, Max force: %.1f N, Max torque: %.1f Nm",
                    forceDisplayRobots.size(), forceDisplayMaxForce, forceDisplayMaxTorque);

        forceDisplayWindow = std::make_unique<ForceDisplayWindow>(nullptr, node);
        forceDisplayWindow->setWindowTitle(QString::fromStdString(forceDisplayWindowTitle));
        forceDisplayWindow->setMaxForce(forceDisplayMaxForce);
        // 如果你的 ForceDisplayWindow 支持设置最大力矩
        // forceDisplayWindow->setMaxTorque(forceDisplayMaxTorque);

        for (const auto& robotName : forceDisplayRobots) {
            QString qRobotName = QString::fromStdString(robotName);
            QString topicName = QString("/%1/%2").arg(qRobotName, QString::fromStdString(forceDisplayTopicSuffix));
            forceDisplayWindow->addRobot(qRobotName, topicName);
            RCLCPP_INFO(node->get_logger(), "  Added robot: %s -> %s",
                        robotName.c_str(), topicName.toStdString().c_str());
        }

        forceDisplayWindow->resize(950, 600);
        forceDisplayWindow->move(currentX, currentY);
        forceDisplayWindow->show();
    }

    // 检查是否至少有一个窗口
    if (!mainWindow && !positionErrorWindow && !forceDisplayWindow) {
        RCLCPP_ERROR(node->get_logger(), "No windows enabled! At least one window must be enabled.");
        RCLCPP_ERROR(node->get_logger(), "Set enable_main_window, enable_position_error_display, or enable_force_display to true");
        rclcpp::shutdown();
        return 1;
    }

    // ROS2 spin 线程
    std::thread spin_thread([node]() {
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(node);
        while (rclcpp::ok() && !g_shutdown_requested) {
            executor.spin_some(std::chrono::milliseconds(10));
        }
    });

    int ret = app.exec();

    g_shutdown_requested = true;
    rclcpp::shutdown();
    if (spin_thread.joinable()) {
        spin_thread.join();
    }

    return ret;
}