// src/exp_interface/teleoperation_experiment.cpp
#include "exp_interface/teleoperation_experiment.h"
#include "minder1_franka_interface/utils.hpp"
#include "minder1_franka_interface/control_interfaces.hpp"

bool TeleoperationExperiment::loadExperimentParameters() {
    // 创建控制器
    controller_ = std::make_shared<TeleoperationExperimentController>(adpt_imp_, ros_rate_);

    // 从节点加载配置
    controller_->loadConfigFromNode(node_);

    // 设置变阻抗模式 (VIC_algo_name_ 在基类中已加载)
    controller_->setVariableMode(VIC_algo_name_);

    RCLCPP_INFO(node_->get_logger(),
        "[TeleoperationExperiment] Parameters loaded, VIC_algo=%s",
        VIC_algo_name_.c_str());

    return true;
}

bool TeleoperationExperiment::initializeExperiment() {
    // 注册键盘监听
    keyManager_->addListener(trajectory_.get());
    keyManager_->addListener(controller_.get());

    // 设置轨迹生成器
    controller_->setTrajectoryGenerator(trajectory_.get());

    // 设置初始位姿
    controller_->setInitialPose(start_tcp_);

    // 初始化轨迹模式
    trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);

    // 初始化外部目标位姿
    external_target_pose_ = arm_->tcp->actual->position.T();

    // 初始化记录文件
    record_exp_state_ = record_->addDataFile(ns_ + "_tele_state");
    record_exp_data_ = record_->addDataFile(ns_ + "_tele_data");

    RCLCPP_INFO(node_->get_logger(), "[TeleoperationExperiment] Initialized");

  if (node_->has_parameter("Y_axis_bias")) {
    node_->get_parameter("Y_axis_bias", Y_axis_bias_);
  } else {
    node_->declare_parameter("Y_axis_bias", 0.0);
    node_->get_parameter("Y_axis_bias", Y_axis_bias_);
  }
  //   std::cout <<"@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@@" <<std::endl;
  // std::cout << "Y_axis_bias" << Y_axis_bias_ << std::endl;

    return true;
}

void TeleoperationExperiment::updateExperimentState() {
    // 更新位置误差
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
}

void TeleoperationExperiment::handleControlStartup() {
    if (controlListener_->mode == 0 && controlListener_->control_active_) {
        std::cout << "[TeleoperationExperiment] Control active" << std::endl;
        if (generator_) {
            generator_->start_control_loop();
        }
        controlListener_->mode = 1;
        arm_->mode = 1;
    }
    else if (controlListener_->mode == 1 && controlListener_->mode != 2 && controlListener_->get_next_point_flag()) {
        // trajectory_->simEnterKeyPress();
        controller_->handleEvent(TeleoperationEvent::START);
        handleTrajectorySetup();
    }
    else if (controlListener_->mode == 1 && controlListener_->external_control_active_) {
        std::cout << "[TeleoperationExperiment] External control active" << std::endl;
        controller_->handleEvent(TeleoperationEvent::START_TELEOPERATION);
        // keyManager_->stop();
        controlListener_->mode = 2;
        arm_->mode = 2;
        external_target_pose_ = trajectory_->MPC_trajectory[0].pose.T();
    }
}


void TeleoperationExperiment::handleTrajectorySetup() {

    if (controller_->shouldSetupInitTrajectory()) {
        Eigen::Matrix<double, 6, 1> Fr = Eigen::Matrix<double, 6, 1>::Zero();
        trajectory_->addTrajectory(::Pose(start_tcp_), 0.05, 1, 10, 0.5, 5, 50, Fr);
        trajectory_->simEnterKeyPress();
        trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
        controller_->clearSetupInitTrajectoryFlag();
    }
}

void TeleoperationExperiment::computeDesiredState() {
    TeleoperationState state = controller_->getCurrentState();

    switch (state) {
        case TeleoperationState::MOVING_TO_INIT:
            arm_->tcp->desired->position = trajectory_->MPC_trajectory[0].pose;
            arm_->tcp->desired->vel.setZero();
            break;

        case TeleoperationState::TELEOPERATION_RUNNING:
            if (arm_->mode == 2) {
              arm_->tcp->desired->position = external_target_pose_;
              arm_->tcp->desired->position.trans()[1] = arm_->tcp->desired->position.trans()[1] + Y_axis_bias_;
            }else {
              arm_->tcp->desired->position = arm_->tcp->actual->position;
            }
            arm_->tcp->desired->vel.setZero();
            break;

        case TeleoperationState::WAIT_FOR_START:
        case TeleoperationState::TELEOPERATION_PAUSED:
            arm_->tcp->desired->position = arm_->tcp->desired->position;
            arm_->tcp->desired->vel.setZero();
            break;

        default:
            break;
    }
}

Eigen::Matrix<double, 6, 1> TeleoperationExperiment::computeImpedanceForce() {
    Eigen::Matrix<double, 6, 1> imp_command_force;
    imp_command_force.setZero();

    ImpedanceAlgorithm algo = adpt_imp_->getCurrentAlgorithm();

    if (algo == ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT) {
        imp_command_force = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get())
                            - arm_->tcp->actual->force * 0.6;

    } else if (algo == ImpedanceAlgorithm::FREE_DRAG ||
               algo == ImpedanceAlgorithm::TELE_LEADER_CONSTANT) {
        imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
            arm_->tcp->desired.get(), arm_->tcp->actual.get())
            - arm_->tcp->actual->force;

    } else if (algo == ImpedanceAlgorithm::ADAPTIVE) {
      // 计算 F_com

      Eigen::Matrix<double, 6, 1> F_com;
      F_com.setZero();
      F_com.head(3) = adpt_imp_->ap_.e.trans * adpt_imp_->ap_.F_com.trans / adpt_imp_->ap_.e_norm.trans;
      F_com.tail(3) = adpt_imp_->ap_.e.rot * adpt_imp_->ap_.F_com.rot / adpt_imp_->ap_.e_norm.rot;


      // if (ns_.find("leader") == std::string::npos) {
      //   F_com.setZero();
      // }

      arm_->tcp->desired->force = - external_target_wrench_;
      arm_->tcp->desired->vel = external_target_velocity_;

      // adpt_imp_->H() << 6.0, 6.0, 6.0, 0.2, 0.2, 0.2;

      // adpt_imp_->K() << 800, 800, 800, 20, 20, 20;
      // adpt_imp_->target_K_ << 800, 800, 800, 20, 20, 20;
      // adpt_imp_->D() << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      // adpt_imp_->target_D_ << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
      // adpt_imp_->target_Kv_ << 80.0, 80.0, 80.0, 5.0, 5.0, 5.0;

      imp_command_force = arm_->CD.lambda * adpt_imp_->HInverseMatrix() * (
    (-(arm_->tcp->actual->position - arm_->tcp->desired->position).array() *
        adpt_imp_->target_K_.array()).matrix()
    + (-(arm_->tcp->actual->vel - arm_->tcp->desired->vel).array() *
        adpt_imp_->target_Kv_.array()).matrix()
    + (-arm_->tcp->actual->vel.array() * adpt_imp_->target_D_.array()).matrix()
    + (arm_->tcp->actual->force - arm_->tcp->desired->force))
    - (arm_->tcp->actual->force - arm_->tcp->desired->force) - F_com + external_target_wrench_;

    }else if (algo == ImpedanceAlgorithm::HIGH_CONSTANT) {
      arm_->tcp->desired->force = - external_target_wrench_;
      arm_->tcp->desired->vel = external_target_velocity_;

      imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
      arm_->tcp->desired.get(), arm_->tcp->actual.get())
      - (arm_->tcp->actual->force - arm_->tcp->desired->force) + external_target_wrench_ ;

    }else {
        // CONSTANT 或其他算法
        imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
            arm_->tcp->desired.get(), arm_->tcp->actual.get())
            - arm_->tcp->actual->force;
    }

    return imp_command_force;
}

void TeleoperationExperiment::publishRosTopics() {
    if (!tcp_pose_publisher_ || !tcp_velocity_publisher_ || !tcp_external_wrench_publisher_) {
        return;
    }

    // 发布 TCP 位姿
    auto pose_msg = geometry_msgs::msg::PoseStamped();
    pose_msg.header.stamp = node_->get_clock()->now();
    pose_msg.header.frame_id = "tcp";
    minder1_franka_interface::eigenMatrixToGeometryPose(
        arm_->tcp->actual->position.T(), pose_msg.pose);
    tcp_pose_publisher_->publish(pose_msg);


    // 发布 velocity
    geometry_msgs::msg::WrenchStamped velocity_msg;
    velocity_msg.header.stamp = node_->get_clock()->now();
    velocity_msg.header.frame_id = "tcp";
    velocity_msg.wrench.force.x = arm_->tcp->actual->vel[0];
    velocity_msg.wrench.force.y = arm_->tcp->actual->vel[1];
    velocity_msg.wrench.force.z = arm_->tcp->actual->vel[2];
    velocity_msg.wrench.torque.x = arm_->tcp->actual->vel[3];
    velocity_msg.wrench.torque.y = arm_->tcp->actual->vel[4];
    velocity_msg.wrench.torque.z = arm_->tcp->actual->vel[5];
    tcp_velocity_publisher_->publish(velocity_msg);

    // 发布外部力/力矩
    geometry_msgs::msg::WrenchStamped wrench_msg;
    wrench_msg.header.stamp = node_->get_clock()->now();
    wrench_msg.header.frame_id = "tcp";
    wrench_msg.wrench.force.x = arm_->tcp->actual->force[0];
    wrench_msg.wrench.force.y = arm_->tcp->actual->force[1];
    wrench_msg.wrench.force.z = arm_->tcp->actual->force[2];
    wrench_msg.wrench.torque.x = arm_->tcp->actual->force[3];
    wrench_msg.wrench.torque.y = arm_->tcp->actual->force[4];
    wrench_msg.wrench.torque.z = arm_->tcp->actual->force[5];
    tcp_external_wrench_publisher_->publish(wrench_msg);
}

void TeleoperationExperiment::recordExperimentData() {
    // 记录实验状态
    int temp_state = static_cast<int>(controller_->getCurrentState());
    int temp_mode = controlListener_->mode;

    // 记录实验数据
    const auto& data = controller_->getData();
    double duration = data.experimentDuration;
    int running = data.isRunning ? 1 : 0;

    record_->pushData(record_exp_state_, timeStamp_,
        &temp_mode,
        &temp_state
        );

    // TCP 位置
    double error_trans = (arm_->tcp->actual->position.trans() - arm_->tcp->desired->position.trans()).norm();
    double error_rot = (arm_->tcp->actual->position.rot() - arm_->tcp->desired->position.rot()).norm();
    double vel_trans = arm_->tcp->actual->vel.head(3).norm();
    double vel_rot = arm_->tcp->actual->vel.tail(3).norm();
    double force_trans = arm_->tcp->actual->force.head(3).norm();
    double force_rot = arm_->tcp->actual->force.tail(3).norm();
    double power_trans = arm_->tcp->actual->vel.head(3).transpose() * arm_->tcp->actual->force.head(3);
    double power_rot = arm_->tcp->actual->vel.tail(3).transpose() * arm_->tcp->actual->force.tail(3);

    record_->pushData(record_exp_data_, timeStamp_,
        &duration, &running,
        &error_trans, &vel_trans, &force_trans, &power_trans,
        &adpt_imp_->ap_.H_n.trans, &adpt_imp_->ap_.Kp.trans, &adpt_imp_->ap_.D.trans, &adpt_imp_->ap_.Kv.trans,
        &error_rot, &vel_rot, &force_rot, &power_rot,
        &adpt_imp_->ap_.H_n.rot, &adpt_imp_->ap_.Kp.rot, &adpt_imp_->ap_.D.rot, &adpt_imp_->ap_.Kv.rot,
        &adpt_imp_->ap_.F_com.trans, &adpt_imp_->ap_.F_com.rot);
}

void TeleoperationExperiment::shutdownExperiment() {
    RCLCPP_INFO(node_->get_logger(), "[TeleoperationExperiment] Shutdown");

    if (keyManager_) {
        keyManager_->stop();
    }

    controller_.reset();
}