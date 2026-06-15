// biceps_curl_experiment.cpp
#include "exp_interface/biceps_curl_experiment.h"
#include "minder1_franka_interface/utils.hpp"
#include "minder1_franka_interface/control_interfaces.hpp"

bool BicepsCurlExperiment::loadExperimentParameters() {
    // 创建控制器
    controller_ = std::make_shared<BicepsCurlExperimentController>(adpt_imp_, ros_rate_);

    // 从节点加载配置
    controller_->loadConfigFromNode(node_);

    // 获取 bias_force
    bias_force_ = controller_->bais_force;

    // VIC_algo_name_ 已在基类 loadCommonParameters() 中加载，直接使用
    // 设置变阻抗模式
    controller_->setVariableMode(VIC_algo_name_);

    RCLCPP_INFO(node_->get_logger(),
        "Biceps curl params loaded, bias_force=%.2f, VIC_algo=%s",
        bias_force_, VIC_algo_name_.c_str());

    return true;
}

bool BicepsCurlExperiment::initializeExperiment() {
    // 注册键盘监听 - 轨迹生成器也需要监听
    keyManager_->addListener(trajectory_.get());
    keyManager_->addListener(controller_.get());

    // 注册到控制节点
    controlListener_->registerBicepsCurlExperiment(controller_);

    // 设置轨迹生成器
    controller_->setTrajectoryGenerator(trajectory_.get());

    // 设置初始位姿
    controller_->setInitialPose(start_tcp_);

    // 初始化轨迹模式
    trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);

    // 初始化外部目标位姿 - 使用基类的 external_target_pose_
    external_target_pose_ = arm_->tcp->actual->position.T();

    // 双臂同步
    bool is_left = (arm_id_.find("left") != std::string::npos);
    std::string self_name = is_left ? "left_leader_arm" : "right_leader_arm";
    std::string other_name = is_left ? "right_leader_arm" : "left_leader_arm";
    sync_ = std::make_unique<ArmSync>(node_, self_name, other_name);

    // 初始化记录文件
    record_exp_state_ = record_->addDataFile(ns_ + "_exp_state");
    record_exp_data_ = record_->addDataFile(ns_ + "_exp_data");

    return true;
}

void BicepsCurlExperiment::updateExperimentState() {
    // 位置误差更新已在基类 updateCommonState() 中处理
    // 这里可以添加额外的位置误差处理（如果需要）
    Eigen::Vector3d position_error = arm_->tcp->actual->position.trans() -
                                      arm_->tcp->desired->position.trans();
    controlListener_->setPositionError(position_error);

    // 处理轨迹设置
    handleTrajectorySetup();

    // 获取轨迹完成状态
    bool trajectoryCompleted = false;
    if (controller_->needsTrajectoryTracking()) {
        trajectory_->updateMPCTrajectory();
        trajectoryCompleted = trajectory_->isFinished();
    }

    // 更新控制器
    controller_->update(
        arm_->tcp->actual->position.T(),
        arm_->tcp->actual->vel,
        trajectoryCompleted
    );

    // 处理同步
    handleSyncFittedData();

    // 处理阻抗算法切换
    handleImpedanceSwitch();

    // 更新圆周参数
    if (controller_->isExperimentActive()) {
        circleVector_ = controller_->getCircelVector();
        circleRadius_ = controller_->getCircelRedais();
    }
}

void BicepsCurlExperiment::handleControlStartup() {
    // 控制启动逻辑 - 与原始代码保持一致
    // 使用基类注入的 generator_
    if (controlListener_->mode == 0 && controlListener_->control_active_) {
        // 启动控制循环
        std::cout << "franka control active" << std::endl;
        if (generator_) {
            generator_->start_control_loop();
        }
        controlListener_->mode = 1;
        arm_->mode = 1;
    }
    else if (controlListener_->mode == 1 &&
             controlListener_->mode != 2 &&
             controlListener_->get_next_point_flag()) {
        // 获取下一个轨迹点
        trajectory_->simEnterKeyPress();
    }
    else if (controlListener_->mode == 1 &&
             controlListener_->external_control_active_) {
        // 切换到外部控制模式
        std::cout << "external control active" << std::endl;
        keyManager_->stop();
        controlListener_->mode = 2;
        arm_->mode = 2;
        external_target_pose_ = trajectory_->MPC_trajectory[0].pose.T();
    }
}

void BicepsCurlExperiment::handleImpedanceSwitch() {
    // 阻抗算法运行时切换
    // 使用基类的 varibale_impedance_active_ 标志
    if (!varibale_impedance_active_ &&
        controlListener_->mode > 0 &&
        controlListener_->varibale_impedance_active_) {
        varibale_impedance_active_ = true;
        adpt_imp_->switchAlgorithm(VIC_algo_name_);
        RCLCPP_INFO(node_->get_logger(), "Switched to %s impedance", VIC_algo_name_.c_str());
    }
}

void BicepsCurlExperiment::publishRosTopics() {
  if (!tcp_pose_publisher_ || !tcp_external_wrench_publisher_) {
    return;
  }

  // 发布 TCP 位姿
  auto pose_msg = geometry_msgs::msg::PoseStamped();
  pose_msg.header.stamp = node_->get_clock()->now();
  pose_msg.header.frame_id = "tcp";

  // 添加命名空间前缀
  minder1_franka_interface::eigenMatrixToGeometryPose(arm_->tcp->actual->position.T(), pose_msg.pose);
  tcp_pose_publisher_->publish(pose_msg);

  // 发布外部力/力矩
  geometry_msgs::msg::WrenchStamped wrench_msg;
  wrench_msg.header.stamp = node_->now();
  wrench_msg.header.frame_id = "tcp";
  wrench_msg.wrench.force.x = arm_->tcp->actual->force[0];
  wrench_msg.wrench.force.y = arm_->tcp->actual->force[1];
  wrench_msg.wrench.force.z = arm_->tcp->actual->force[2];
  wrench_msg.wrench.torque.x = arm_->tcp->actual->force[3];
  wrench_msg.wrench.torque.y = arm_->tcp->actual->force[4];
  wrench_msg.wrench.torque.z = arm_->tcp->actual->force[5];
  tcp_external_wrench_publisher_->publish(wrench_msg);
}

void BicepsCurlExperiment::handleTrajectorySetup() {
    Eigen::Matrix<double, 6, 1> Fr = Eigen::Matrix<double, 6, 1>::Zero();

    if (controller_->shouldSetupInitTrajectory()) {
        trajectory_->addTrajectory(::Pose(start_tcp_), 0.05, 1, 10, 0.5, 5, 50, Fr);
        trajectory_->simEnterKeyPress();
        trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
        controller_->clearSetupInitTrajectoryFlag();
    }

    if (controller_->shouldTrajectoryRecorded()) {
        auto temp_pose = arm_->tcp->actual->position;
        temp_pose.trans()[0] += 0.001;
        temp_pose.rot() = ::Pose(start_tcp_).rot();
        trajectory_->addTrajectory(::Pose(arm_->tcp->actual->position), 0.05, 1, 10, 0.5, 5, 50, Fr);
        trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
        trajectory_->simEnterKeyPress();
        trajectory_->updateMPCTrajectory();
        controller_->clearSetupTrajectoryRecorded();
    }

    if (controller_->shouldSetupFittedStartTrajectory()) {
        Eigen::Matrix4d fittedStart = controller_->getFittedStartPose();
        fittedStart.block<3,3>(0, 0) = ::Pose(start_tcp_).rot();
        trajectory_->addTrajectory(::Pose(fittedStart), 0.05, 1, 10, 0.5, 5, 50, Fr);
        trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
        trajectory_->simEnterKeyPress();
        controller_->clearSetupFittedStartTrajectoryFlag();
    }
}

void BicepsCurlExperiment::handleSyncFittedData() {
    if (controller_->shouldSetupSynFittedData()) {
        if (!sync_started_) {
            fittedData_ = controller_->getthieFitDate();
            sync_->startSync(fittedData_);
            sync_started_ = true;
            RCLCPP_INFO(node_->get_logger(), "Start Sync fitted data...");
        }

        if (sync_->update()) {
            auto other_param = sync_->getOtherParam();
            RCLCPP_INFO(node_->get_logger(),
                "Sync fitted data finished: [%.2f, %.2f, %.2f, %.2f]",
                other_param[0], other_param[1], other_param[2], other_param[3]);

            controller_->synFitDate(other_param);
            controller_->clearSetupSynFittedData();
            sync_started_ = false;
        }
    }
}

void BicepsCurlExperiment::computeDesiredState() {
    ExperimentState state = controller_->getCurrentState();

    switch (state) {
        case ExperimentState::MOVING_TO_INIT:
        case ExperimentState::MOVING_TO_FITTED_START:
        case ExperimentState::TRAJECTORY_RECORDED:
            arm_->tcp->desired->position = trajectory_->MPC_trajectory[0].pose;
            arm_->tcp->desired->vel.setZero();
            break;

        case ExperimentState::FREE_DRAG_MODE:
        case ExperimentState::TRAJECTORY_RECORDING:
            arm_->tcp->desired->position = arm_->tcp->actual->position;
            arm_->tcp->desired->position.rot() = ::Pose(start_tcp_).rot();
            arm_->tcp->desired->vel.setZero();
            break;

        case ExperimentState::EXPERIMENT_RUNNING:
            arm_->tcp->desired->position = ::Pose(controller_->getCurrentTargetPose());
            arm_->tcp->desired->vel = controller_->getTargetVelocity();
            break;

        case ExperimentState::EXPERIMENT_PAUSED:
        case ExperimentState::WAIT_FOR_FREE_DRAG:
        case ExperimentState::WAIT_FOR_EXPERIMENT:
            // 保持当前期望位置不变
            break;

        case ExperimentState::IDLE:
        case ExperimentState::EXPERIMENT_COMPLETED:
        case ExperimentState::ERROR_STATE:
        default:
            // 维持当前期望位置
            break;
    }
}

Eigen::Matrix<double, 6, 1> BicepsCurlExperiment::computeImpedanceForce() {
    Eigen::Matrix<double, 6, 1> imp_command_force;
    imp_command_force.setZero();

    // 计算 F_com
    Eigen::Matrix<double, 6, 1> F_com;
    F_com.setZero();
    F_com.head(3) = adpt_imp_->ap_.e.trans * adpt_imp_->ap_.F_com.trans / adpt_imp_->ap_.e_norm.trans;
    F_com.tail(3) = adpt_imp_->ap_.e.rot * adpt_imp_->ap_.F_com.rot / adpt_imp_->ap_.e_norm.rot;

    // 计算圆周运动向心力
    Eigen::Matrix<double, 6, 1> circle_force;
    circle_force.setZero();
    double circle_vel_desired = std::sqrt(
        std::pow(arm_->tcp->desired->vel[0], 2) +
        std::pow(arm_->tcp->desired->vel[2], 2));

    // 防止除以零
    if (circleRadius_ > 1e-6) {
        circle_force.head(3) = circleVector_ * circle_vel_desired * circle_vel_desired / circleRadius_;
    }

    // 根据不同算法计算阻抗力
    ImpedanceAlgorithm algo = adpt_imp_->getCurrentAlgorithm();

    if (algo == ImpedanceAlgorithm::ADAPTIVE) {
        arm_->tcp->desired->force[2] = -bias_force_;

        imp_command_force = arm_->CD.lambda * adpt_imp_->ap_.H.inverse() * (
            (-(arm_->tcp->actual->position - arm_->tcp->desired->position).array() *
                adpt_imp_->target_K_.array()).matrix()
            + (-(arm_->tcp->actual->vel - arm_->tcp->desired->vel).array() *
                adpt_imp_->target_Kv_.array()).matrix()
            + (-arm_->tcp->actual->vel.array() * adpt_imp_->target_D_.array()).matrix()
            + (arm_->tcp->actual->force - arm_->tcp->desired->force))
            - F_com - (arm_->tcp->actual->force - arm_->tcp->desired->force) + circle_force;

    } else if (algo == ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT) {
        imp_command_force = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get())
                            - arm_->tcp->actual->force * 0.6;

    } else if (algo == ImpedanceAlgorithm::FREE_DRAG ||
               algo == ImpedanceAlgorithm::TELE_LEADER_CONSTANT) {
        arm_->tcp->desired->force[2] = -bias_force_;

        imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
            arm_->tcp->desired.get(), arm_->tcp->actual.get())
            - (arm_->tcp->actual->force - arm_->tcp->desired->force);

    } else {
        // CONSTANT 或其他算法
        imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
            arm_->tcp->desired.get(), arm_->tcp->actual.get())
            - arm_->tcp->actual->force;
    }

    // 添加偏置力补偿
    imp_command_force[2] = imp_command_force[2] + bias_force_;

    return imp_command_force;
}

void BicepsCurlExperiment::recordExperimentData() {
    // 记录实验状态
    int temp_state = static_cast<int>(controller_->getCurrentState());
    int temp_mode = controlListener_->mode;

    record_->pushData(record_exp_state_, timeStamp_,
        &temp_mode,
        &temp_state);

    // 记录实验数据
    const auto& data = controller_->getExperimentData();
    double elbow_x = data.elbowPosition[0];
    double elbow_y = data.elbowPosition[1];
    double elbow_z = data.elbowPosition[2];
    double currentAngle = data.currentAngle;
    double targetAngle = data.targetAngle;
    int currentLap = data.currentLap;
    int movingUp = data.movingUp ? 1 : 0;

    double desired_circle_vel = controller_->getTargetVelocity().norm();
    double circle_vel = std::sqrt(
        std::pow(arm_->tcp->actual->vel[0], 2) +
        std::pow(arm_->tcp->actual->vel[2], 2));
    double circle_force = std::sqrt(
        std::pow(arm_->tcp->actual->force[0], 2) +
        std::pow(arm_->tcp->actual->force[2] + bias_force_, 2));

    record_->pushData(record_exp_data_, timeStamp_,
        &elbow_x, &elbow_y, &elbow_z,
        &currentAngle, &targetAngle,
        &currentLap, &movingUp,
        &desired_circle_vel, &circle_vel, &circle_force);
}

void BicepsCurlExperiment::shutdownExperiment() {
    RCLCPP_INFO(node_->get_logger(), "Biceps curl experiment shutdown");

    // 停止 KeyManager（如果还在运行）
    if (keyManager_) {
        keyManager_->stop();
    }

    // 可以添加其他清理逻辑
    controller_.reset();
}