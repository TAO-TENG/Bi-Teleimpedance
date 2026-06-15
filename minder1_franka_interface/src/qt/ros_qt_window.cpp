// ros_qt_window.cpp - 广播控制版本完整实现（优化版）

#include "qt/ros_qt_window.h"

#include <sstream>
#include <iomanip>
#include <algorithm>
#include <QScrollArea>
#include <QScrollBar>

// ============================================================================
// RobotStatusCard 实现 - 更紧凑的版本
// ============================================================================

RobotStatusCard::RobotStatusCard(const QString& robotName, QWidget* parent)
    : QFrame(parent)
    , robotName_(robotName) {
    setupUi();
}

void RobotStatusCard::setupUi() {
    setFrameStyle(QFrame::StyledPanel);
    setStyleSheet(
        "RobotStatusCard {"
        "  background-color: #2d3748;"
        "  border: 1px solid #4a5568;"
        "  border-radius: 6px;"
        "  padding: 4px;"
        "}"
        "RobotStatusCard:hover {"
        "  border-color: #63b3ed;"
        "}");
    setMinimumHeight(70);
    setMaximumHeight(90);

    QVBoxLayout* mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(4);
    mainLayout->setContentsMargins(8, 6, 8, 6);

    // ===== 第一行：状态指示器 + 名称 + 状态标签 =====
    QHBoxLayout* headerLayout = new QHBoxLayout();
    headerLayout->setSpacing(6);

    statusIndicator_ = new QFrame();
    statusIndicator_->setFixedSize(10, 10);
    statusIndicator_->setStyleSheet(
        "QFrame { background-color: #718096; border-radius: 5px; }");
    headerLayout->addWidget(statusIndicator_);

    robotNameLabel_ = new QLabel(robotName_);
    robotNameLabel_->setStyleSheet(
        "font-size: 11px; font-weight: bold; color: white;");
    headerLayout->addWidget(robotNameLabel_);

    headerLayout->addStretch();

    stateLabel_ = new QLabel("UNKNOWN");
    stateLabel_->setStyleSheet(
        "font-size: 9px; font-weight: bold; color: #a0aec0; padding: 2px 6px;"
        "background-color: #4a5568; border-radius: 3px;");
    headerLayout->addWidget(stateLabel_);

    mainLayout->addLayout(headerLayout);

    // ===== 第二行：阶段进度指示器（更小） =====
    QHBoxLayout* phaseLayout = new QHBoxLayout();
    phaseLayout->setSpacing(2);

    const char* phaseLabels[] = {"1", "2", "3", "4", "5", "✓"};
    for (int i = 0; i < 6; ++i) {
        phaseIndicators_[i] = new QLabel(phaseLabels[i]);
        phaseIndicators_[i]->setFixedSize(16, 16);
        phaseIndicators_[i]->setAlignment(Qt::AlignCenter);
        phaseIndicators_[i]->setStyleSheet(
            "QLabel { background-color: #4a5568; color: #718096;"
            "  border-radius: 8px; font-size: 8px; font-weight: bold; }");
        phaseLayout->addWidget(phaseIndicators_[i]);

        if (i < 5) {
            QFrame* connector = new QFrame();
            connector->setFixedSize(6, 2);
            connector->setStyleSheet("background-color: #4a5568;");
            phaseLayout->addWidget(connector);
        }
    }
    phaseLayout->addStretch();

    mainLayout->addLayout(phaseLayout);

    // ===== 第三行：圈数进度（更紧凑） =====
    QHBoxLayout* progressLayout = new QHBoxLayout();
    progressLayout->setSpacing(6);

    lapLabel_ = new QLabel("Lap: 0/0");
    lapLabel_->setStyleSheet("color: #a0aec0; font-size: 9px;");
    progressLayout->addWidget(lapLabel_);

    progressBar_ = new QProgressBar();
    progressBar_->setRange(0, 100);
    progressBar_->setValue(0);
    progressBar_->setFixedHeight(8);
    progressBar_->setTextVisible(false);
    progressBar_->setStyleSheet(
        "QProgressBar { background-color: #4a5568; border: none; border-radius: 4px; }"
        "QProgressBar::chunk { background-color: #48bb78; border-radius: 4px; }");
    progressLayout->addWidget(progressBar_, 1);

    phaseLabel_ = new QLabel("Idle");
    phaseLabel_->setStyleSheet("color: #b794f4; font-size: 9px;");
    phaseLabel_->setAlignment(Qt::AlignRight);
    phaseLabel_->setMinimumWidth(60);
    progressLayout->addWidget(phaseLabel_);

    mainLayout->addLayout(progressLayout);

    // ===== 错误显示（默认隐藏，更紧凑） =====
    errorFrame_ = new QFrame();
    errorFrame_->setStyleSheet(
        "QFrame { background-color: #742a2a; border-radius: 3px; padding: 2px; }");
    errorFrame_->setVisible(false);
    QHBoxLayout* errorLayout = new QHBoxLayout(errorFrame_);
    errorLayout->setContentsMargins(4, 2, 4, 2);
    QLabel* errorIcon = new QLabel("⚠");
    errorIcon->setStyleSheet("color: #fc8181; font-size: 9px;");
    errorLayout->addWidget(errorIcon);
    errorLabel_ = new QLabel("");
    errorLabel_->setStyleSheet("color: #feb2b2; font-size: 9px;");
    errorLabel_->setWordWrap(true);
    errorLayout->addWidget(errorLabel_, 1);
    mainLayout->addWidget(errorFrame_);
}

void RobotStatusCard::updateStatus(const RobotStatus& status) {
    stateLabel_->setText(status.experimentState);

    QString indicatorColor;
    QString stateStyle;

    if (status.hasError || status.experimentState == "ERROR_STATE") {
        indicatorColor = "#e53e3e";
        stateStyle = "font-size: 9px; font-weight: bold; color: #fc8181; padding: 2px 6px;"
                     "background-color: #742a2a; border-radius: 3px;";
    } else if (status.isStale()) {
        indicatorColor = "#d69e2e";
        stateStyle = "font-size: 9px; font-weight: bold; color: #ecc94b; padding: 2px 6px;"
                     "background-color: #744210; border-radius: 3px;";
    } else if (status.experimentState == "EXPERIMENT_RUNNING") {
        indicatorColor = "#48bb78";
        stateStyle = "font-size: 9px; font-weight: bold; color: #68d391; padding: 2px 6px;"
                     "background-color: #276749; border-radius: 3px;";
    } else if (status.experimentState == "EXPERIMENT_PAUSED") {
        indicatorColor = "#ecc94b";
        stateStyle = "font-size: 9px; font-weight: bold; color: #ecc94b; padding: 2px 6px;"
                     "background-color: #744210; border-radius: 3px;";
    } else if (status.experimentState == "EXPERIMENT_COMPLETED") {
        indicatorColor = "#4299e1";
        stateStyle = "font-size: 9px; font-weight: bold; color: #63b3ed; padding: 2px 6px;"
                     "background-color: #2c5282; border-radius: 3px;";
    } else if (status.isActive) {
        indicatorColor = "#48bb78";
        stateStyle = "font-size: 9px; font-weight: bold; color: #a0aec0; padding: 2px 6px;"
                     "background-color: #4a5568; border-radius: 3px;";
    } else {
        indicatorColor = "#718096";
        stateStyle = "font-size: 9px; font-weight: bold; color: #718096; padding: 2px 6px;"
                     "background-color: #2d3748; border-radius: 3px;";
    }

    statusIndicator_->setStyleSheet(
        QString("QFrame { background-color: %1; border-radius: 5px; }").arg(indicatorColor));
    stateLabel_->setStyleSheet(stateStyle);

    lapLabel_->setText(QString("Lap: %1/%2").arg(status.currentLap).arg(status.totalLaps));
    if (status.totalLaps > 0) {
        progressBar_->setValue((status.currentLap * 100) / status.totalLaps);
    } else {
        progressBar_->setValue(0);
    }

    phaseLabel_->setText(status.phase);

    int currentPhase = getPhaseForState(status.experimentState);
    for (int i = 0; i < 6; ++i) {
        if (i < currentPhase) {
            phaseIndicators_[i]->setStyleSheet(
                "QLabel { background-color: #48bb78; color: white;"
                "  border-radius: 8px; font-size: 8px; font-weight: bold; }");
        } else if (i == currentPhase) {
            phaseIndicators_[i]->setStyleSheet(
                "QLabel { background-color: #4299e1; color: white;"
                "  border-radius: 8px; font-size: 8px; font-weight: bold; }");
        } else {
            phaseIndicators_[i]->setStyleSheet(
                "QLabel { background-color: #4a5568; color: #718096;"
                "  border-radius: 8px; font-size: 8px; font-weight: bold; }");
        }
    }

    if (!status.errorMessage.isEmpty()) {
        errorLabel_->setText(status.errorMessage);
        errorFrame_->setVisible(true);
    } else {
        errorFrame_->setVisible(false);
    }
}

int RobotStatusCard::getPhaseForState(const QString& state) {
    if (state == "IDLE" || state == "UNKNOWN") return 0;
    if (state == "MOVING_TO_INIT") return 1;
    if (state == "WAIT_FOR_FREE_DRAG" || state == "FREE_DRAG_MODE" ||
        state == "TRAJECTORY_RECORDING" || state == "TRAJECTORY_RECORDED") return 2;
    if (state == "FITTING_TRAJECTORY" || state == "MOVING_TO_FITTED_START") return 3;
    if (state == "WAIT_FOR_EXPERIMENT" || state == "EXPERIMENT_RUNNING" ||
        state == "EXPERIMENT_PAUSED") return 4;
    if (state == "EXPERIMENT_COMPLETED") return 5;
    return 0;
}

// ============================================================================
// RosQtWindow 实现
// ============================================================================

RosQtWindow::RosQtWindow(QWidget* parent, rclcpp::Node::SharedPtr node)
    : QWidget(parent)
    , node_(node)
    , robotCardsLayout_(nullptr)
    , torqueDisplaysLayout_(nullptr)
    , globalErrorFrame_(nullptr)
    , globalErrorLabel_(nullptr)
    , statusUpdateTimer_(nullptr)
    , isUpdatingUI_(false) {

    for (int i = 0; i < 6; ++i) phaseProgressLabels_[i] = nullptr;
    for (int i = 0; i < 5; ++i) phaseConnectors_[i] = nullptr;

    setupUi();

    // ROS 发布者
    pub_ = node_->create_publisher<std_msgs::msg::String>("control_start", 10);
    experiment_cmd_pub_ = node_->create_publisher<std_msgs::msg::String>("experiment_command", 10);

    // 信号连接 - 使用 QueuedConnection 确保线程安全
    connect(this, &RosQtWindow::experimentStatusUpdated,
            this, &RosQtWindow::onExperimentStatusReceived,
            Qt::QueuedConnection);
    connect(this, &RosQtWindow::updateMatrixDisplay,
            this, &RosQtWindow::onUpdateMatrixDisplay,
            Qt::QueuedConnection);
    connect(this, &RosQtWindow::robotDiscovered,
            this, &RosQtWindow::onRobotDiscovered,
            Qt::QueuedConnection);
    connect(this, &RosQtWindow::robotLost,
            this, &RosQtWindow::onRobotLost,
            Qt::QueuedConnection);

    // 定时器 - 优化频率
    rosCheckTimer_ = new QTimer(this);
    connect(rosCheckTimer_, &QTimer::timeout, this, &RosQtWindow::checkRosStatus);
    rosCheckTimer_->start(1000);  // 1秒检查一次ROS状态

    statusUpdateTimer_ = new QTimer(this);
    connect(statusUpdateTimer_, &QTimer::timeout, this, &RosQtWindow::updateRobotStatusDisplay);
    statusUpdateTimer_->start(250);  // 250ms更新一次状态显示

    heartbeatTimer_ = new QTimer(this);
    connect(heartbeatTimer_, &QTimer::timeout, this, &RosQtWindow::checkRobotHeartbeat);
    heartbeatTimer_->start(HEARTBEAT_CHECK_INTERVAL_MS);

    discoveryTimer_ = new QTimer(this);
    connect(discoveryTimer_, &QTimer::timeout, this, &RosQtWindow::discoverRobots);
    discoveryTimer_->start(DISCOVERY_INTERVAL_MS);

    // 初始化机器人
    initializeRobotsFromParameter();

    // 初次发现
    QTimer::singleShot(500, this, &RosQtWindow::discoverRobots);

    setWindowTitle("Multi-Robot Experiment Control (Broadcast Mode)");
    resize(1100, 850);
}

RosQtWindow::~RosQtWindow() {
    for (auto& pair : robotStatusCards_) {
        delete pair.second;
    }
}

void RosQtWindow::setupUi() {
    QVBoxLayout* mainLayout = new QVBoxLayout(this);
    mainLayout->setSpacing(5);
    mainLayout->setContentsMargins(5, 5, 5, 5);

    mainTabWidget_ = new QTabWidget(this);
    mainLayout->addWidget(mainTabWidget_);

    createBasicControlTab();
    createExperimentTab();
}

void RosQtWindow::createBasicControlTab() {
    QWidget* basicTab = new QWidget();
    QVBoxLayout* basicLayout = new QVBoxLayout(basicTab);

    QGroupBox* controlGroup = new QGroupBox("Basic Control");
    controlGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; border: 2px solid #4a5568; border-radius: 8px;"
        "  margin-top: 10px; padding: 10px; padding-top: 20px; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }");
    QVBoxLayout* controlLayout = new QVBoxLayout(controlGroup);

    button_ = new QPushButton("Control Start");
    button_->setMinimumHeight(40);
    controlLayout->addWidget(button_);
    connect(button_, &QPushButton::clicked, this, &RosQtWindow::onButtonClicked);

    button_waypoint = new QPushButton("Next Way Point");
    button_waypoint->setMinimumHeight(40);
    controlLayout->addWidget(button_waypoint);
    connect(button_waypoint, &QPushButton::clicked, this, &RosQtWindow::onButtonClicked_Waypoint);

    start_variable_impedance = new QPushButton("Start Variable Impedance");
    start_variable_impedance->setMinimumHeight(40);
    controlLayout->addWidget(start_variable_impedance);
    connect(start_variable_impedance, &QPushButton::clicked, this, &RosQtWindow::onButtonClicked_variable_impedance);

    start_external_control = new QPushButton("Start External Control");
    start_external_control->setMinimumHeight(40);
    controlLayout->addWidget(start_external_control);
    connect(start_external_control, &QPushButton::clicked, this, &RosQtWindow::onButtonClicked_externalControl);

    basicLayout->addWidget(controlGroup);

    QGroupBox* torqueGroup = new QGroupBox("Robot Torque Commands");
    torqueGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; border: 2px solid #4a5568; border-radius: 8px;"
        "  margin-top: 10px; padding: 10px; padding-top: 20px; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }");
    torqueDisplaysLayout_ = new QVBoxLayout(torqueGroup);
    torqueDisplaysLayout_->setSpacing(5);

    basicLayout->addWidget(torqueGroup);
    basicLayout->addStretch();

    mainTabWidget_->addTab(basicTab, "Basic Control");
}

void RosQtWindow::createExperimentTab() {
    QWidget* experimentTab = new QWidget();
    QHBoxLayout* mainLayout = new QHBoxLayout(experimentTab);
    mainLayout->setSpacing(10);
    mainLayout->setContentsMargins(10, 10, 10, 10);

    // ===== 左侧：控制面板 =====
    QWidget* leftPanel = new QWidget();
    leftPanel->setFixedWidth(320);
    QVBoxLayout* leftLayout = new QVBoxLayout(leftPanel);
    leftLayout->setContentsMargins(0, 0, 0, 0);
    leftLayout->setSpacing(8);

    createGlobalStatusPanel(leftLayout);
    createPhaseProgressBar(leftLayout);
    createExperimentControlPanel(leftLayout);

    mainLayout->addWidget(leftPanel);

    // ===== 右侧：机器人状态和日志 =====
    QWidget* rightPanel = new QWidget();
    QVBoxLayout* rightLayout = new QVBoxLayout(rightPanel);
    rightLayout->setContentsMargins(0, 0, 0, 0);
    rightLayout->setSpacing(8);

    createRobotStatusPanel(rightLayout);
    createLogPanel(rightLayout);

    mainLayout->addWidget(rightPanel, 1);

    mainTabWidget_->addTab(experimentTab, "Biceps Curl Experiment");
}

void RosQtWindow::createGlobalStatusPanel(QVBoxLayout* layout) {
    globalStatusFrame_ = new QFrame();
    globalStatusFrame_->setStyleSheet(
        "QFrame { background-color: #2d3748; border-radius: 8px; padding: 10px; }");
    QVBoxLayout* statusLayout = new QVBoxLayout(globalStatusFrame_);
    statusLayout->setSpacing(8);

    QLabel* titleLabel = new QLabel("🤖 Multi-Robot Control");
    titleLabel->setStyleSheet("font-size: 16px; font-weight: bold; color: white;");
    statusLayout->addWidget(titleLabel);

    QLabel* subtitleLabel = new QLabel("Broadcast Mode - Commands sent to all active robots");
    subtitleLabel->setStyleSheet("font-size: 10px; color: #a0aec0;");
    subtitleLabel->setWordWrap(true);
    statusLayout->addWidget(subtitleLabel);

    QFrame* separator = new QFrame();
    separator->setFrameShape(QFrame::HLine);
    separator->setStyleSheet("background-color: #4a5568;");
    statusLayout->addWidget(separator);

    QHBoxLayout* countLayout = new QHBoxLayout();
    QLabel* countTitle = new QLabel("Active Robots:");
    countTitle->setStyleSheet("color: #a0aec0;");
    activeRobotCountLabel_ = new QLabel("0");
    activeRobotCountLabel_->setStyleSheet(
        "font-size: 24px; font-weight: bold; color: #48bb78;");
    countLayout->addWidget(countTitle);
    countLayout->addStretch();
    countLayout->addWidget(activeRobotCountLabel_);
    statusLayout->addLayout(countLayout);

    QHBoxLayout* stateLayout = new QHBoxLayout();
    QLabel* stateTitle = new QLabel("Global State:");
    stateTitle->setStyleSheet("color: #a0aec0;");
    globalStateLabel_ = new QLabel("IDLE");
    globalStateLabel_->setStyleSheet(
        "font-size: 14px; font-weight: bold; color: #48bb78; padding: 4px 10px;"
        "background-color: #276749; border-radius: 4px;");
    stateLayout->addWidget(stateTitle);
    stateLayout->addStretch();
    stateLayout->addWidget(globalStateLabel_);
    statusLayout->addLayout(stateLayout);

    layout->addWidget(globalStatusFrame_);

    globalErrorFrame_ = new QFrame();
    globalErrorFrame_->setStyleSheet(
        "QFrame { background-color: #742a2a; border: 2px solid #e53e3e;"
        "  border-radius: 6px; padding: 8px; }");
    globalErrorFrame_->setVisible(false);
    QHBoxLayout* errorLayout = new QHBoxLayout(globalErrorFrame_);
    errorLayout->setContentsMargins(8, 4, 8, 4);
    QLabel* errorIcon = new QLabel("⚠️ ERROR:");
    errorIcon->setStyleSheet("font-weight: bold; color: #fc8181;");
    errorLayout->addWidget(errorIcon);
    globalErrorLabel_ = new QLabel("");
    globalErrorLabel_->setStyleSheet("color: #feb2b2; font-size: 11px;");
    globalErrorLabel_->setWordWrap(true);
    errorLayout->addWidget(globalErrorLabel_, 1);
    layout->addWidget(globalErrorFrame_);
}

void RosQtWindow::createPhaseProgressBar(QVBoxLayout* layout) {
    QFrame* progressFrame = new QFrame();
    progressFrame->setStyleSheet(
        "QFrame { background-color: #2d3748; border-radius: 8px; padding: 8px; }");
    QVBoxLayout* progressLayout = new QVBoxLayout(progressFrame);
    progressLayout->setSpacing(6);

    QLabel* progressTitle = new QLabel("Workflow Progress");
    progressTitle->setStyleSheet("font-weight: bold; color: white; font-size: 12px;");
    progressLayout->addWidget(progressTitle);

    QHBoxLayout* phasesLayout = new QHBoxLayout();
    phasesLayout->setSpacing(0);

    const char* phaseNames[] = {"Init", "Prep", "Teach", "Fit", "Run", "Done"};

    for (int i = 0; i < 6; ++i) {
        QVBoxLayout* phaseItemLayout = new QVBoxLayout();
        phaseItemLayout->setAlignment(Qt::AlignCenter);

        phaseProgressLabels_[i] = new QLabel(QString::number(i + 1));
        phaseProgressLabels_[i]->setFixedSize(26, 26);
        phaseProgressLabels_[i]->setAlignment(Qt::AlignCenter);
        phaseProgressLabels_[i]->setStyleSheet(
            "QLabel { background-color: #4a5568; color: #a0aec0;"
            "  border-radius: 13px; font-weight: bold; font-size: 11px; }");
        phaseItemLayout->addWidget(phaseProgressLabels_[i], 0, Qt::AlignCenter);

        QLabel* nameLabel = new QLabel(phaseNames[i]);
        nameLabel->setStyleSheet("color: #a0aec0; font-size: 9px;");
        nameLabel->setAlignment(Qt::AlignCenter);
        phaseItemLayout->addWidget(nameLabel);

        phasesLayout->addLayout(phaseItemLayout);

        if (i < 5) {
            phaseConnectors_[i] = new QFrame();
            phaseConnectors_[i]->setFixedHeight(2);
            phaseConnectors_[i]->setMinimumWidth(10);
            phaseConnectors_[i]->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
            phaseConnectors_[i]->setStyleSheet("background-color: #4a5568;");

            QVBoxLayout* connectorLayout = new QVBoxLayout();
            connectorLayout->addWidget(phaseConnectors_[i], 0, Qt::AlignVCenter);
            connectorLayout->addSpacing(14);
            phasesLayout->addLayout(connectorLayout);
        }
    }

    progressLayout->addLayout(phasesLayout);
    layout->addWidget(progressFrame);
}

void RosQtWindow::createExperimentControlPanel(QVBoxLayout* layout) {
    // ===== 1. 初始化 =====
    QGroupBox* initGroup = new QGroupBox("1. Initialize");
    initGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; background-color: #2d3748; border: 2px solid #4299e1;"
        "  border-radius: 8px; margin-top: 8px; padding: 8px; padding-top: 18px; color: white; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; color: #63b3ed; }");
    QVBoxLayout* initLayout = new QVBoxLayout(initGroup);
    initLayout->setSpacing(4);

    QPushButton* startBtn = new QPushButton("▶ Start All Robots");
    startBtn->setMinimumHeight(38);
    startBtn->setStyleSheet(
        "QPushButton { background-color: #3182ce; color: white; font-weight: bold;"
        "  border: none; border-radius: 6px; font-size: 12px; }"
        "QPushButton:hover { background-color: #4299e1; }"
        "QPushButton:pressed { background-color: #2c5282; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    startBtn->setProperty("command", QString("biceps_curl.start"));
    connect(startBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["start"] = startBtn;
    initLayout->addWidget(startBtn);
    layout->addWidget(initGroup);

    // ===== 2. 轨迹示教 =====
    QGroupBox* teachGroup = new QGroupBox("2. Trajectory Teaching");
    teachGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; background-color: #2d3748; border: 2px solid #9f7aea;"
        "  border-radius: 8px; margin-top: 8px; padding: 8px; padding-top: 18px; color: white; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; color: #b794f4; }");
    QVBoxLayout* teachLayout = new QVBoxLayout(teachGroup);
    teachLayout->setSpacing(4);

    QPushButton* freeDragBtn = new QPushButton("✋ Enable Free Drag");
    freeDragBtn->setMinimumHeight(32);
    freeDragBtn->setStyleSheet(
        "QPushButton { background-color: #805ad5; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #9f7aea; }"
        "QPushButton:pressed { background-color: #6b46c1; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    freeDragBtn->setProperty("command", QString("biceps_curl.enable_free_drag"));
    connect(freeDragBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["enable_free_drag"] = freeDragBtn;
    teachLayout->addWidget(freeDragBtn);

    QHBoxLayout* recordLayout = new QHBoxLayout();
    recordLayout->setSpacing(4);

    QPushButton* startRecordBtn = new QPushButton("● Start");
    startRecordBtn->setMinimumHeight(32);
    startRecordBtn->setStyleSheet(
        "QPushButton { background-color: #c53030; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #e53e3e; }"
        "QPushButton:pressed { background-color: #9b2c2c; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    startRecordBtn->setProperty("command", QString("biceps_curl.start_recording"));
    connect(startRecordBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["start_recording"] = startRecordBtn;
    recordLayout->addWidget(startRecordBtn);

    QPushButton* stopRecordBtn = new QPushButton("■ Stop");
    stopRecordBtn->setMinimumHeight(32);
    stopRecordBtn->setStyleSheet(
        "QPushButton { background-color: #744210; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #975a16; }"
        "QPushButton:pressed { background-color: #5a3510; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    stopRecordBtn->setProperty("command", QString("biceps_curl.stop_recording"));
    connect(stopRecordBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["stop_recording"] = stopRecordBtn;
    recordLayout->addWidget(stopRecordBtn);
    teachLayout->addLayout(recordLayout);

    QPushButton* fitBtn = new QPushButton(" Moving To Exp Start");
    fitBtn->setMinimumHeight(32);
    fitBtn->setStyleSheet(
        "QPushButton { background-color: #2f855a; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #48bb78; }"
        "QPushButton:pressed { background-color: #276749; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    fitBtn->setProperty("command", QString("biceps_curl.moving_to_exp_start"));
    connect(fitBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["moving_to_exp_start"] = fitBtn;
    teachLayout->addWidget(fitBtn);
    layout->addWidget(teachGroup);

    // ===== 3. 实验运行 =====
    QGroupBox* runGroup = new QGroupBox("3. Run Experiment");
    runGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; background-color: #2d3748; border: 2px solid #48bb78;"
        "  border-radius: 8px; margin-top: 8px; padding: 8px; padding-top: 18px; color: white; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; color: #68d391; }");
    QVBoxLayout* runLayout = new QVBoxLayout(runGroup);
    runLayout->setSpacing(4);

    QHBoxLayout* lapsLayout = new QHBoxLayout();
    QLabel* lapsLabel = new QLabel("Laps:");
    lapsLabel->setStyleSheet("color: #a0aec0; font-size: 11px;");
    totalLapsSpinBox_ = new QSpinBox();
    totalLapsSpinBox_->setRange(1, 100);
    totalLapsSpinBox_->setValue(3);
    totalLapsSpinBox_->setFixedWidth(60);
    totalLapsSpinBox_->setStyleSheet(
        "QSpinBox { background-color: #4a5568; color: white; border: 1px solid #718096;"
        "  border-radius: 4px; padding: 3px; }"
        "QSpinBox::up-button, QSpinBox::down-button { width: 16px; }");
    lapsLayout->addWidget(lapsLabel);
    lapsLayout->addWidget(totalLapsSpinBox_);
    lapsLayout->addStretch();
    runLayout->addLayout(lapsLayout);

    QPushButton* runBtn = new QPushButton("🏃 Run Experiment");
    runBtn->setMinimumHeight(38);
    runBtn->setStyleSheet(
        "QPushButton { background-color: #38a169; color: white; font-weight: bold;"
        "  border: none; border-radius: 6px; font-size: 12px; }"
        "QPushButton:hover { background-color: #48bb78; }"
        "QPushButton:pressed { background-color: #276749; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    runBtn->setProperty("command", QString("biceps_curl.run_experiment"));
    runBtn->setProperty("requireConfirm", true);
    connect(runBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["run_experiment"] = runBtn;
    runLayout->addWidget(runBtn);

    QHBoxLayout* pauseResumeLayout = new QHBoxLayout();
    pauseResumeLayout->setSpacing(4);

    QPushButton* pauseBtn = new QPushButton("⏸ Pause");
    pauseBtn->setMinimumHeight(32);
    pauseBtn->setStyleSheet(
        "QPushButton { background-color: #d69e2e; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #ecc94b; }"
        "QPushButton:pressed { background-color: #b7791f; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    pauseBtn->setProperty("command", QString("biceps_curl.pause"));
    connect(pauseBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["pause"] = pauseBtn;
    pauseResumeLayout->addWidget(pauseBtn);

    QPushButton* resumeBtn = new QPushButton("▶ Resume");
    resumeBtn->setMinimumHeight(32);
    resumeBtn->setStyleSheet(
        "QPushButton { background-color: #319795; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #38b2ac; }"
        "QPushButton:pressed { background-color: #285e61; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    resumeBtn->setProperty("command", QString("biceps_curl.resume"));
    connect(resumeBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["resume"] = resumeBtn;
    pauseResumeLayout->addWidget(resumeBtn);
    runLayout->addLayout(pauseResumeLayout);

    QPushButton* stopBtn = new QPushButton("⏹ Stop");
    stopBtn->setMinimumHeight(32);
    stopBtn->setStyleSheet(
        "QPushButton { background-color: #c53030; color: white; font-weight: bold;"
        "  border: none; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #e53e3e; }"
        "QPushButton:pressed { background-color: #9b2c2c; }"
        "QPushButton:disabled { background-color: #4a5568; color: #718096; }");
    stopBtn->setProperty("command", QString("biceps_curl.stop"));
    stopBtn->setProperty("requireConfirm", true);
    connect(stopBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["stop"] = stopBtn;
    runLayout->addWidget(stopBtn);
    layout->addWidget(runGroup);

    // ===== 4. 安全 =====
    QGroupBox* safetyGroup = new QGroupBox("4. Safety");
    safetyGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; background-color: #2d3748; border: 2px solid #fc8181;"
        "  border-radius: 8px; margin-top: 8px; padding: 8px; padding-top: 18px; color: white; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; color: #feb2b2; }");
    QVBoxLayout* safetyLayout = new QVBoxLayout(safetyGroup);
    safetyLayout->setSpacing(4);

    QPushButton* resetBtn = new QPushButton("🔄 Reset All");
    resetBtn->setMinimumHeight(32);
    resetBtn->setStyleSheet(
        "QPushButton { background-color: #4a5568; color: white; font-weight: bold;"
        "  border: 2px solid #718096; border-radius: 5px; font-size: 11px; }"
        "QPushButton:hover { background-color: #718096; }"
        "QPushButton:pressed { background-color: #2d3748; }");
    resetBtn->setProperty("command", QString("biceps_curl.reset"));
    resetBtn->setProperty("requireConfirm", true);
    connect(resetBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["reset"] = resetBtn;
    safetyLayout->addWidget(resetBtn);

    QPushButton* emergencyBtn = new QPushButton("🛑 EMERGENCY STOP ALL");
    emergencyBtn->setMinimumHeight(45);
    emergencyBtn->setStyleSheet(
        "QPushButton { background-color: #e53e3e; color: white; font-weight: bold;"
        "  border: 3px solid #fc8181; border-radius: 6px; font-size: 12px; }"
        "QPushButton:hover { background-color: #c53030; }"
        "QPushButton:pressed { background-color: #9b2c2c; }");
    emergencyBtn->setProperty("command", QString("biceps_curl.emergency_stop"));
    connect(emergencyBtn, &QPushButton::clicked, this, &RosQtWindow::onExperimentCommandClicked);
    experimentButtons_["emergency_stop"] = emergencyBtn;
    safetyLayout->addWidget(emergencyBtn);
    layout->addWidget(safetyGroup);

    layout->addStretch();
}

void RosQtWindow::createRobotStatusPanel(QVBoxLayout* layout) {
    QGroupBox* statusGroup = new QGroupBox("Robot Status Monitor");
    statusGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; background-color: #1a202c; border: 2px solid #4a5568;"
        "  border-radius: 8px; margin-top: 8px; padding: 8px; padding-top: 18px; color: white; }"
        "QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 5px; }");

    // 设置最大高度限制，给日志更多空间
    statusGroup->setMaximumHeight(350);

    QVBoxLayout* statusLayout = new QVBoxLayout(statusGroup);
    statusLayout->setSpacing(4);

    QLabel* infoLabel = new QLabel(
        "Green = active, Yellow = timeout, Red = error");
    infoLabel->setStyleSheet("color: #718096; font-size: 9px;");
    infoLabel->setWordWrap(true);
    statusLayout->addWidget(infoLabel);

    QScrollArea* scrollArea = new QScrollArea();
    scrollArea->setWidgetResizable(true);
    scrollArea->setStyleSheet(
        "QScrollArea { border: none; background-color: transparent; }"
        "QScrollBar:vertical { background-color: #2d3748; width: 6px; }"
        "QScrollBar::handle:vertical { background-color: #4a5568; border-radius: 3px; }"
        "QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }");

    QWidget* scrollContent = new QWidget();
    robotCardsLayout_ = new QVBoxLayout(scrollContent);
    robotCardsLayout_->setSpacing(6);
    robotCardsLayout_->setContentsMargins(2, 2, 2, 2);
    robotCardsLayout_->addStretch();

    scrollArea->setWidget(scrollContent);
    statusLayout->addWidget(scrollArea);

    layout->addWidget(statusGroup);
}

void RosQtWindow::createLogPanel(QVBoxLayout* layout) {
    QGroupBox* logGroup = new QGroupBox("Event Log");
    logGroup->setStyleSheet(
        "QGroupBox { font-weight: bold; border: 1px solid #4a5568; border-radius: 6px;"
        "  margin-top: 8px; padding-top: 15px; color: #a0aec0; }");
    // 移除最大高度限制，让日志占用更多空间
    logGroup->setMinimumHeight(200);
    QVBoxLayout* logLayout = new QVBoxLayout(logGroup);

    experimentLog_ = new QTextEdit();
    experimentLog_->setReadOnly(true);
    experimentLog_->setStyleSheet(
        "QTextEdit { background-color: #1a202c; color: #a0aec0; border: none;"
        "  border-radius: 4px; font-family: monospace; font-size: 10px; }");
    logLayout->addWidget(experimentLog_);

    layout->addWidget(logGroup, 1);  // stretch factor = 1，占用剩余空间
}

// ============================================================================
// 机器人管理
// ============================================================================

void RosQtWindow::initializeRobotsFromParameter() {
    if (!node_->has_parameter("robot_node_names")) {
        node_->declare_parameter<std::vector<std::string>>("robot_node_names", std::vector<std::string>());
    }

    std::vector<std::string> robot_node_names;
    if (node_->get_parameter("robot_node_names", robot_node_names) && !robot_node_names.empty()) {
        for (const auto& name : robot_node_names) {
            QString robotName = QString::fromStdString(name);

            if (robotName.startsWith("/")) {
                robotName = robotName.mid(1);
            }

            configuredRobots_.insert(robotName);
            createRobotInterface(robotName);
            logMessage(QString("Configured robot from parameter: %1").arg(robotName));
        }
    } else {
        logMessage("No robots in parameters. Will auto-discover.", "WARN");
    }
}

void RosQtWindow::createRobotInterface(const QString& robotName) {
    QString normalizedName = robotName;
    if (normalizedName.startsWith("/")) {
        normalizedName = normalizedName.mid(1);
    }

    if (robotStatusCards_.find(normalizedName) != robotStatusCards_.end()) {
        return;
    }

    if (robotStatuses_.find(normalizedName) != robotStatuses_.end()) {
        return;
    }

    RobotStatus status;
    status.name = normalizedName;
    status.isActive = false;
    robotStatuses_[normalizedName] = status;

    std::string torqueTopic = "/" + normalizedName.toStdString() + "/torque_command";
    auto torqueSub = node_->create_subscription<std_msgs::msg::Float64MultiArray>(
        torqueTopic, 10,
        [this, normalizedName](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
            if (msg->data.size() >= 7) {
                auto it = robotStatuses_.find(normalizedName);
                if (it == robotStatuses_.end()) return;

                auto& status = it->second;
                status.isActive = true;
                status.lastUpdateTime = QDateTime::currentDateTime();
                for (int i = 0; i < 7; ++i) {
                    status.torqueCommand(i) = msg->data[i];
                }

                Eigen::MatrixXd matrix(7, 1);
                for (int i = 0; i < 7; ++i) {
                    matrix(i, 0) = msg->data[i];
                }
                emit updateMatrixDisplay(normalizedName, matrix);
            }
        });
    torque_subscribers_[normalizedName] = torqueSub;

    std::string statusTopic = "/" + normalizedName.toStdString() + "/experiment_status";
    auto statusSub = node_->create_subscription<std_msgs::msg::String>(
        statusTopic, 10,
        [this, normalizedName](const std_msgs::msg::String::SharedPtr msg) {
            emit experimentStatusUpdated(normalizedName, QString::fromStdString(msg->data));
        });
    status_subscribers_[normalizedName] = statusSub;

    RobotStatusCard* card = new RobotStatusCard(normalizedName);
    robotStatusCards_[normalizedName] = card;

    int insertIndex = robotCardsLayout_->count() - 1;
    if (insertIndex < 0) insertIndex = 0;
    robotCardsLayout_->insertWidget(insertIndex, card);

    if (torqueDisplaysLayout_) {
        QHBoxLayout* rowLayout = new QHBoxLayout();
        QLabel* label = new QLabel(normalizedName + ":");
        label->setMinimumWidth(100);
        rowLayout->addWidget(label);

        QLineEdit* display = new QLineEdit();
        display->setReadOnly(true);
        display->setPlaceholderText("Waiting for data...");
        rowLayout->addWidget(display);

        torqueDisplaysLayout_->addLayout(rowLayout);
        torqueDisplays_[normalizedName] = display;
    }

    RCLCPP_INFO(node_->get_logger(), "Created interface for robot: %s",
                normalizedName.toStdString().c_str());
}

void RosQtWindow::removeRobotInterface(const QString& robotName) {
    torque_subscribers_.erase(robotName);
    status_subscribers_.erase(robotName);

    if (robotStatusCards_.find(robotName) != robotStatusCards_.end()) {
        robotCardsLayout_->removeWidget(robotStatusCards_[robotName]);
        delete robotStatusCards_[robotName];
        robotStatusCards_.erase(robotName);
    }

    if (torqueDisplays_.find(robotName) != torqueDisplays_.end()) {
        delete torqueDisplays_[robotName];
        torqueDisplays_.erase(robotName);
    }

    robotStatuses_.erase(robotName);
    discoveredRobots_.erase(robotName);
}

void RosQtWindow::updateRobotStatusDisplay() {
    // 防止重入
    if (isUpdatingUI_) return;
    isUpdatingUI_ = true;

    int activeCount = getActiveRobotCount();

    // 只有当值变化时才更新，减少闪烁
    if (activeRobotCountLabel_->text() != QString::number(activeCount)) {
        activeRobotCountLabel_->setText(QString::number(activeCount));
    }

    for (auto& pair : robotStatusCards_) {
        if (robotStatuses_.find(pair.first) != robotStatuses_.end()) {
            pair.second->updateStatus(robotStatuses_[pair.first]);
        }
    }

    updateGlobalState();
    updatePhaseProgress();

    isUpdatingUI_ = false;
}

bool RosQtWindow::isRobotActive(const QString& robotName) const {
    auto it = robotStatuses_.find(robotName);
    if (it == robotStatuses_.end()) return false;
    return it->second.isActive && !it->second.isStale();
}

std::vector<QString> RosQtWindow::getActiveRobots() const {
    std::vector<QString> active;
    for (const auto& pair : robotStatuses_) {
        if (pair.second.isActive && !pair.second.isStale()) {
            active.push_back(pair.first);
        }
    }
    return active;
}

int RosQtWindow::getActiveRobotCount() const {
    return static_cast<int>(getActiveRobots().size());
}

// ============================================================================
// 状态更新
// ============================================================================

void RosQtWindow::onExperimentStatusReceived(const QString& robotName, const QString& status) {
    parseAndUpdateStatus(robotName, status);
}

void RosQtWindow::parseAndUpdateStatus(const QString& robotName, const QString& jsonStatus) {
    if (robotStatuses_.find(robotName) == robotStatuses_.end()) {
        return;
    }

    RobotStatus& status = robotStatuses_[robotName];
    status.lastUpdateTime = QDateTime::currentDateTime();
    status.isActive = true;

    QJsonDocument doc = QJsonDocument::fromJson(jsonStatus.toUtf8());
    if (!doc.isObject()) {
        status.experimentState = jsonStatus;
    } else {
        QJsonObject obj = doc.object();

        if (obj.contains("state")) status.experimentState = obj["state"].toString();
        if (obj.contains("current_lap")) status.currentLap = obj["current_lap"].toInt();
        if (obj.contains("total_laps")) status.totalLaps = obj["total_laps"].toInt();
        if (obj.contains("trajectory_points")) status.trajectoryPoints = obj["trajectory_points"].toInt();
        if (obj.contains("current_angle")) status.currentAngle = obj["current_angle"].toDouble();
        if (obj.contains("phase")) status.phase = obj["phase"].toString();

        if (obj.contains("error") && !obj["error"].toString().isEmpty()) {
            status.errorMessage = obj["error"].toString();
            status.hasError = true;
        } else {
            status.errorMessage.clear();
            status.hasError = false;
        }
    }

    if (robotStatusCards_.find(robotName) != robotStatusCards_.end()) {
        robotStatusCards_[robotName]->updateStatus(status);
    }
}

QString RosQtWindow::determineGlobalState() const {
    std::vector<QString> activeRobots = getActiveRobots();

    if (activeRobots.empty()) {
        return "NO_ROBOTS";
    }

    if (anyRobotHasError()) {
        return "ERROR";
    }

    std::map<QString, int> stateCounts;
    for (const auto& robotName : activeRobots) {
        const auto& status = robotStatuses_.at(robotName);
        stateCounts[status.experimentState]++;
    }

    if (stateCounts.size() == 1) {
        return stateCounts.begin()->first;
    }

    if (stateCounts.count("ERROR_STATE") > 0) return "ERROR";
    if (stateCounts.count("EXPERIMENT_RUNNING") > 0) return "RUNNING_MIXED";
    if (stateCounts.count("EXPERIMENT_PAUSED") > 0) return "PAUSED_MIXED";

    return "MIXED";
}

bool RosQtWindow::allRobotsInState(const QString& state) const {
    std::vector<QString> activeRobots = getActiveRobots();
    if (activeRobots.empty()) return false;

    for (const auto& robotName : activeRobots) {
        if (robotStatuses_.at(robotName).experimentState != state) {
            return false;
        }
    }
    return true;
}

bool RosQtWindow::anyRobotInState(const QString& state) const {
    for (const auto& pair : robotStatuses_) {
        if (pair.second.isActive && !pair.second.isStale() &&
            pair.second.experimentState == state) {
            return true;
        }
    }
    return false;
}

bool RosQtWindow::anyRobotHasError() const {
    for (const auto& pair : robotStatuses_) {
        if (pair.second.isActive && !pair.second.isStale() &&
            (pair.second.hasError || pair.second.experimentState == "ERROR_STATE")) {
            return true;
        }
    }
    return false;
}

void RosQtWindow::updateGlobalState() {
    QString globalState = determineGlobalState();

    // 只有状态变化时才更新
    if (globalStateLabel_->text() == globalState) {
        return;
    }

    globalStateLabel_->setText(globalState);

    QString bgColor, textColor;

    if (globalState == "NO_ROBOTS") {
        bgColor = "#4a5568";
        textColor = "#718096";
    } else if (globalState == "ERROR" || globalState.contains("ERROR")) {
        bgColor = "#742a2a";
        textColor = "#fc8181";
    } else if (globalState == "EXPERIMENT_RUNNING" || globalState.contains("RUNNING")) {
        bgColor = "#276749";
        textColor = "#68d391";
    } else if (globalState == "EXPERIMENT_PAUSED" || globalState.contains("PAUSED")) {
        bgColor = "#744210";
        textColor = "#ecc94b";
    } else if (globalState == "EXPERIMENT_COMPLETED") {
        bgColor = "#2c5282";
        textColor = "#63b3ed";
    } else if (globalState == "MIXED") {
        bgColor = "#553c9a";
        textColor = "#b794f4";
    } else {
        bgColor = "#2d3748";
        textColor = "#a0aec0";
    }

    globalStateLabel_->setStyleSheet(
        QString("font-size: 14px; font-weight: bold; color: %1; padding: 4px 10px;"
                "background-color: %2; border-radius: 4px;").arg(textColor, bgColor));

    if (anyRobotHasError()) {
        QStringList errors;
        for (const auto& pair : robotStatuses_) {
            if (pair.second.hasError && !pair.second.errorMessage.isEmpty()) {
                errors << QString("%1: %2").arg(pair.first, pair.second.errorMessage);
            }
        }
        globalErrorLabel_->setText(errors.join("\n"));
        globalErrorFrame_->setVisible(true);
    } else {
        globalErrorFrame_->setVisible(false);
    }
}

void RosQtWindow::updateButtonStates() {
    // 防止频繁更新
    static QDateTime lastUpdate;
    QDateTime now = QDateTime::currentDateTime();
    if (lastUpdate.isValid() && lastUpdate.msecsTo(now) < 100) {
        return;
    }
    lastUpdate = now;

    int activeCount = getActiveRobotCount();

    if (activeCount == 0) {
        for (auto& pair : experimentButtons_) {
            if (pair.second) {
                pair.second->setEnabled(pair.first == "emergency_stop");
            }
        }
        return;
    }

    if (experimentButtons_.count("emergency_stop")) {
        experimentButtons_["emergency_stop"]->setEnabled(true);
    }

    QString globalState = determineGlobalState();

    for (auto& pair : experimentButtons_) {
        if (pair.second && pair.first != "emergency_stop") {
            pair.second->setEnabled(false);
        }
    }

    if (globalState == "MIXED" || globalState.contains("MIXED")) {
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
        return;
    }

    if (globalState == "IDLE" || globalState == "NO_ROBOTS") {
        if (experimentButtons_.count("start")) experimentButtons_["start"]->setEnabled(activeCount > 0);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "MOVING_TO_INIT") {
        if (experimentButtons_.count("stop")) experimentButtons_["stop"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "WAIT_FOR_FREE_DRAG") {
        if (experimentButtons_.count("enable_free_drag")) experimentButtons_["enable_free_drag"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "FREE_DRAG_MODE") {
        if (experimentButtons_.count("start_recording")) experimentButtons_["start_recording"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "TRAJECTORY_RECORDING") {
        if (experimentButtons_.count("stop_recording")) experimentButtons_["stop_recording"]->setEnabled(true);
    }
    else if (globalState == "FITTING_TRAJECTORY") {
        if (experimentButtons_.count("moving_to_exp_start")) experimentButtons_["moving_to_exp_start"]->setEnabled(true);
        if (experimentButtons_.count("enable_free_drag")) experimentButtons_["enable_free_drag"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "FITTING_TRAJECTORY" || globalState == "MOVING_TO_FITTED_START") {
        if (experimentButtons_.count("stop")) experimentButtons_["stop"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "WAIT_FOR_EXPERIMENT") {
        if (experimentButtons_.count("run_experiment")) experimentButtons_["run_experiment"]->setEnabled(true);
        if (experimentButtons_.count("enable_free_drag")) experimentButtons_["enable_free_drag"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "EXPERIMENT_RUNNING") {
        if (experimentButtons_.count("pause")) experimentButtons_["pause"]->setEnabled(true);
        if (experimentButtons_.count("stop")) experimentButtons_["stop"]->setEnabled(true);
    }
    else if (globalState == "EXPERIMENT_PAUSED") {
        if (experimentButtons_.count("resume")) experimentButtons_["resume"]->setEnabled(true);
        if (experimentButtons_.count("stop")) experimentButtons_["stop"]->setEnabled(true);
    }
    else if (globalState == "EXPERIMENT_COMPLETED") {
        if (experimentButtons_.count("run_experiment")) experimentButtons_["run_experiment"]->setEnabled(true);
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
    else if (globalState == "ERROR" || globalState == "ERROR_STATE") {
        if (experimentButtons_.count("reset")) experimentButtons_["reset"]->setEnabled(true);
    }
}

void RosQtWindow::updatePhaseProgress() {
    int minPhase = 5;
    std::vector<QString> activeRobots = getActiveRobots();

    if (activeRobots.empty()) {
        minPhase = 0;
    } else {
        for (const auto& robotName : activeRobots) {
            int phase = getPhaseForState(robotStatuses_[robotName].experimentState);
            minPhase = std::min(minPhase, phase);
        }
    }

    for (int i = 0; i < 6; ++i) {
        if (phaseProgressLabels_[i]) {
            if (i < minPhase) {
                phaseProgressLabels_[i]->setStyleSheet(
                    "QLabel { background-color: #48bb78; color: white;"
                    "  border-radius: 13px; font-weight: bold; font-size: 11px; }");
            } else if (i == minPhase) {
                phaseProgressLabels_[i]->setStyleSheet(
                    "QLabel { background-color: #4299e1; color: white;"
                    "  border-radius: 13px; font-weight: bold; font-size: 11px; }");
            } else {
                phaseProgressLabels_[i]->setStyleSheet(
                    "QLabel { background-color: #4a5568; color: #a0aec0;"
                    "  border-radius: 13px; font-weight: bold; font-size: 11px; }");
            }
        }

        if (i < 5 && phaseConnectors_[i]) {
            phaseConnectors_[i]->setStyleSheet(
                QString("background-color: %1;").arg(i < minPhase ? "#48bb78" : "#4a5568"));
        }
    }
}

int RosQtWindow::getPhaseForState(const QString& state) {
    if (state == "IDLE" || state == "UNKNOWN") return 0;
    if (state == "MOVING_TO_INIT") return 1;
    if (state == "WAIT_FOR_FREE_DRAG" || state == "FREE_DRAG_MODE" ||
        state == "TRAJECTORY_RECORDING" || state == "TRAJECTORY_RECORDED") return 2;
    if (state == "FITTING_TRAJECTORY" || state == "MOVING_TO_FITTED_START") return 3;
    if (state == "WAIT_FOR_EXPERIMENT" || state == "EXPERIMENT_RUNNING" ||
        state == "EXPERIMENT_PAUSED") return 4;
    if (state == "EXPERIMENT_COMPLETED") return 5;
    return 0;
}

// ============================================================================
// 命令发送（广播）
// ============================================================================

void RosQtWindow::onExperimentCommandClicked() {
    QPushButton* button = qobject_cast<QPushButton*>(sender());
    if (!button) return;

    QString command = button->property("command").toString();
    bool requireConfirm = button->property("requireConfirm").toBool();

    if (command.isEmpty()) return;

    if (command == "biceps_curl.run_experiment" && totalLapsSpinBox_) {
        int laps = totalLapsSpinBox_->value();
        command = QString("biceps_curl.run_experiment");
    }

    // 禁用按钮防止重复点击
    button->setEnabled(false);
    sendBroadcastCommand(command, requireConfirm);

    // 延迟重新启用按钮
    QTimer::singleShot(300, this, [button]() {
        if (button) {
            button->setEnabled(true);
        }
    });
}

void RosQtWindow::sendBroadcastCommand(const QString& command, bool requireConfirm) {
    int activeCount = getActiveRobotCount();

    if (requireConfirm) {
        QString message = QString(
            "Broadcast command to ALL %1 active robot(s):\n\n%2\n\nProceed?")
            .arg(activeCount)
            .arg(command);

        QMessageBox::StandardButton reply = QMessageBox::question(
            this, "Confirm Broadcast", message,
            QMessageBox::Yes | QMessageBox::No);

        if (reply != QMessageBox::Yes) {
            return;
        }
    }

    std_msgs::msg::String msg;
    msg.data = command.toStdString();
    experiment_cmd_pub_->publish(msg);

    logMessage(QString("📡 BROADCAST [%1 robots]: %2").arg(activeCount).arg(command));

    RCLCPP_INFO(node_->get_logger(), "Broadcast command: %s", command.toStdString().c_str());
}

// ============================================================================
// 机器人发现和心跳
// ============================================================================

void RosQtWindow::onRobotDiscovered(const QString& robotName) {
    QString normalizedName = robotName;
    if (normalizedName.startsWith("/")) {
        normalizedName = normalizedName.mid(1);
    }

    if (robotStatuses_.find(normalizedName) != robotStatuses_.end()) {
        return;
    }

    createRobotInterface(normalizedName);
    discoveredRobots_.insert(normalizedName);
    logMessage(QString("🔍 Discovered robot: %1").arg(normalizedName));
}

void RosQtWindow::onExperimentSelected(int index) {
    Q_UNUSED(index);
}

void RosQtWindow::onRobotLost(const QString& robotName) {
    if (configuredRobots_.find(robotName) == configuredRobots_.end()) {
        removeRobotInterface(robotName);
        logMessage(QString("❌ Lost robot: %1").arg(robotName), "WARN");
    } else {
        if (robotStatuses_.find(robotName) != robotStatuses_.end()) {
            robotStatuses_[robotName].isActive = false;
        }
        logMessage(QString("⚠️ Robot timeout: %1").arg(robotName), "WARN");
    }
}

void RosQtWindow::checkRobotHeartbeat() {
    for (auto& pair : robotStatuses_) {
        if (pair.second.isActive && pair.second.isStale(ROBOT_TIMEOUT_MS)) {
            emit robotLost(pair.first);
        }
    }
}

void RosQtWindow::discoverRobots() {
    auto topicNamesAndTypes = node_->get_topic_names_and_types();

    for (const auto& topic : topicNamesAndTypes) {
        QString topicName = QString::fromStdString(topic.first);

        if (topicName.endsWith("/torque_command")) {
            QString robotName = topicName.left(topicName.length() - QString("/torque_command").length());

            if (robotName.startsWith("/")) {
                robotName = robotName.mid(1);
            }

            if (!robotName.isEmpty() &&
                robotStatuses_.find(robotName) == robotStatuses_.end()) {
                emit robotDiscovered(robotName);
            }
        }

        if (topicName.endsWith("/experiment_status")) {
            QString robotName = topicName.left(topicName.length() - QString("/experiment_status").length());

            if (robotName.startsWith("/")) {
                robotName = robotName.mid(1);
            }

            if (!robotName.isEmpty() &&
                robotStatuses_.find(robotName) == robotStatuses_.end()) {
                emit robotDiscovered(robotName);
            }
        }
    }
}

// ============================================================================
// 定时器和日志
// ============================================================================

void RosQtWindow::checkRosStatus() {
    if (!rclcpp::ok()) {
        logMessage("ROS connection lost!", "ERROR");
    }

    // 在这里更新按钮状态，但频率较低（1秒一次）
    updateButtonStates();
}

void RosQtWindow::logMessage(const QString& message, const QString& level) {
    QString timestamp = QDateTime::currentDateTime().toString("hh:mm:ss");
    QString color;

    if (level == "ERROR") {
        color = "#fc8181";
        RCLCPP_ERROR(node_->get_logger(), "%s", message.toStdString().c_str());
    } else if (level == "WARN") {
        color = "#ecc94b";
        RCLCPP_WARN(node_->get_logger(), "%s", message.toStdString().c_str());
    } else {
        color = "#a0aec0";
        RCLCPP_INFO(node_->get_logger(), "%s", message.toStdString().c_str());
    }

    QString logEntry = QString("<span style='color:%1'>[%2] %3</span>")
        .arg(color, timestamp, message);
    experimentLog_->append(logEntry);

    // 自动滚动到底部
    experimentLog_->verticalScrollBar()->setValue(
        experimentLog_->verticalScrollBar()->maximum());
}

// ============================================================================
// 基础控制按钮
// ============================================================================

void RosQtWindow::onButtonClicked() {
    std_msgs::msg::String msg;
    msg.data = "start_robot_control";
    pub_->publish(msg);
    logMessage("Published: start_robot_control");
}

void RosQtWindow::onButtonClicked_Waypoint() {
    std_msgs::msg::String msg;
    msg.data = "next_waypoint";
    pub_->publish(msg);
    logMessage("Published: next_waypoint");
}

void RosQtWindow::onButtonClicked_variable_impedance() {
    std_msgs::msg::String msg;
    msg.data = "start_variable_impedance";
    pub_->publish(msg);
    logMessage("Published: start_variable_impedance");
}

void RosQtWindow::onButtonClicked_externalControl() {
    std_msgs::msg::String msg;
    msg.data = "start_external_control";
    pub_->publish(msg);
    logMessage("Published: start_external_control");
}

void RosQtWindow::onUpdateMatrixDisplay(const QString& robot, const Eigen::MatrixXd& matrix) {
    auto it = torqueDisplays_.find(robot);
    if (it != torqueDisplays_.end()) {
        std::stringstream ss;
        ss << std::fixed << std::setprecision(3);
        ss << "[";
        for (int i = 0; i < matrix.rows(); ++i) {
            if (i > 0) ss << ", ";
            ss << matrix(i, 0);
        }
        ss << "]";
        it->second->setText(QString::fromStdString(ss.str()));
    }
}