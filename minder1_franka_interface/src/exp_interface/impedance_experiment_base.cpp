// impedance_experiment_base.cpp
#include "exp_interface/impedance_experiment_base.h"
#include "minder1_franka_interface/utils.hpp"
#include "minder1_franka_interface/control_interfaces.hpp"

bool ImpedanceExperimentBase::initialize(
    rclcpp::Node* node,
    Franka* arm,
    const std::string& arm_id,
    double ros_rate)
{

    node_ = node;
    arm_ = arm;
    arm_id_ = arm_id;
    ros_rate_ = ros_rate;

    // 声明和加载通用参数
    declareCommonParameters();
    loadCommonParameters();

    // 初始化通用组件
    initializeCommonComponents();

    // 初始化记录
    initializeRecording();

    // 加载实验特定参数（子类实现）
    if (!loadExperimentParameters()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to load experiment parameters");
        return false;
    }

    // 初始化实验特定组件（子类实现）
    if (!initializeExperiment()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to initialize experiment");
        return false;
    }

    // 初始化机械臂状态
    arm_->tcp->desired->position = arm_->tcp->actual->position;
    external_target_pose_ = arm_->tcp->actual->position.T();
    arm_->tcp->desired->vel.setZero();
    arm_->tcp->desired->force.setZero();
    arm_->tcp->desired->acc.setZero();

    external_target_wrench_.setZero();

    RCLCPP_INFO(node_->get_logger(), "Experiment controller initialized successfully");
    return true;
}

void ImpedanceExperimentBase::declareCommonParameters() {
    node_->declare_parameter("stiffness_tcp",
        std::vector<double>{300.0, 300.0, 300.0, 20.0, 20.0, 20.0});
    node_->declare_parameter("damping_tcp",
        std::vector<double>{20.0, 20.0, 20.0, 3.0, 3.0, 3.0});
    node_->declare_parameter("inertia_tcp",
        std::vector<double>{5.0, 5.0, 5.0, 0.3, 0.3, 0.3});
    node_->declare_parameter("start_tcp_position", std::vector<double>(16, 0.0));
    node_->declare_parameter("end_tcp_position", std::vector<double>(16, 0.0));
    node_->declare_parameter("variable_impedance_type", std::string("constant"));
    node_->declare_parameter("record_folder", std::string(""));
}

void ImpedanceExperimentBase::loadCommonParameters() {
    node_->get_parameter("stiffness_tcp", stiffness_tcp_);
    node_->get_parameter("damping_tcp", damping_tcp_);
    node_->get_parameter("inertia_tcp", inertia_tcp_);
    node_->get_parameter("variable_impedance_type", VIC_algo_name_);
    node_->get_parameter("record_folder", record_folder_);

    std::vector<double> start_tcp_position, end_tcp_position;
    node_->get_parameter("start_tcp_position", start_tcp_position);
    node_->get_parameter("end_tcp_position", end_tcp_position);


    // 填充矩阵
    for (int j = 0; j < 4; ++j) {
        for (int k = 0; k < 4; ++k) {
            start_tcp_(j, k) = start_tcp_position[k * 4 + j];
            end_tcp_(j, k) = end_tcp_position[k * 4 + j];
        }
    }

  std::cout << arm_id_ << "start_tcp_position  " << start_tcp_ << std::endl;


    // 获取namespace
    ns_ = node_->get_namespace();
    if (!ns_.empty() && ns_[0] == '/') {
        ns_ = ns_.substr(1);
    }
    std::replace(ns_.begin(), ns_.end(), '/', '_');
}

void ImpedanceExperimentBase::initializeCommonComponents() {
    // 阻抗控制器
    adpt_imp_ = std::make_shared<VariableImpedance<6>>();
    adpt_imp_->loadParameters(node_, "variable_impedance");
    adpt_imp_->setControlPeriod(1.0 / ros_rate_);
    adpt_imp_->switchAlgorithm(ImpedanceAlgorithm::CONSTANT);

    // 控制节点监听器
    controlListener_ = std::make_unique<ControlNode>(
        node_->shared_from_this(),
        arm_id_,
        &(arm_->joint->commond->force),
        3);
    controlListener_->startPublishing();

    // 键盘管理
    keyManager_ = std::make_unique<KeyManager>(node_->shared_from_this());

    // 轨迹生成器
    trajectory_ = std::make_unique<Cartesian_Trajectory>(1.0 / ros_rate_, 1);
    keyManager_->addListener(trajectory_.get());
    trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);

}

void ImpedanceExperimentBase::initializeRecording() {
    record_ = std::make_unique<Record>(record_folder_, false);

    record_tcp_actual_pose_ = record_->addDataFile(ns_ + "_tcp_actual_pose");
    record_tcp_actual_vel_ = record_->addDataFile(ns_ + "_tcp_actual_vel");
    record_tcp_actual_force_ = record_->addDataFile(ns_ + "_tcp_actual_force");
    record_tcp_desired_pose_ = record_->addDataFile(ns_ + "_tcp_desired_pose");
    record_tcp_desired_vel_ = record_->addDataFile(ns_ + "_tcp_desired_vel");
    record_tcp_desired_force_ = record_->addDataFile(ns_ + "_tcp_desired_force");
    record_stiffness_ = record_->addDataFile(ns_ + "_stiffness");
    record_damping_ = record_->addDataFile(ns_ + "_damping");
    // record_Kv_ = record_->addDataFile(ns_ + "_Kv");
    // record_imp_inertia_ = record_->addDataFile(ns_ + "_imp_inertia");
    // record_imp_inertia_66_ = record_->addDataFile(ns_ + "_imp_inertia_66");
    // record_actual_inertia_66_ = record_->addDataFile(ns_ + "_actual_inertia_66");
    // record_tcp_command_torque_ = record_->addDataFile(ns_ + "_tcp_command_torque");
}

// 修改 update() 函数，加入 handleControlStartup 和 publishRosTopics
void ImpedanceExperimentBase::update() {
  timeStamp_ = Record::Time_Stamp(Record::Time_Type::now());

  // 处理控制启动逻辑
  handleControlStartup();

  // 更新通用状态
  updateCommonState();

  // 更新实验状态（子类实现）
  updateExperimentState();

  // 计算期望状态（子类实现）
  computeDesiredState();

  // 计算控制输出
  computeControlOutput();

  // 发布ROS话题
  publishRosTopics();

  // 记录数据
  recordCommonData();
  recordExperimentData();  // 子类实现

  record_->synchroDataDiffthread();

  loop_counter_++;
}

void ImpedanceExperimentBase::updateCommonState() {
    // 更新位置误差
    Eigen::Vector3d position_error =
        arm_->tcp->actual->position.trans() - arm_->tcp->desired->position.trans();
    controlListener_->setPositionError(position_error);

    // 检查变阻抗激活
    if (!varibale_impedance_active_ &&
        controlListener_->mode > 0 &&
        controlListener_->varibale_impedance_active_) {
        varibale_impedance_active_ = true;
        adpt_imp_->switchAlgorithm(VIC_algo_name_);
        RCLCPP_INFO(node_->get_logger(), "Switched to %s impedance", VIC_algo_name_.c_str());
    }
}

Eigen::Matrix<double, 6, 1> ImpedanceExperimentBase::computeImpedanceForce() {
    Eigen::Matrix<double, 6, 1> force;
    // Eigen::Matrix<double, 6, 1> F_com;
    // F_com.setZero();
    // F_com.head(3) = adpt_imp_->ap_.e.trans * adpt_imp_->ap_.F_com.trans / adpt_imp_->ap_.e_norm.trans;
    // F_com.tail(3) = adpt_imp_->ap_.e.rot * adpt_imp_->ap_.F_com.rot / adpt_imp_->ap_.e_norm.rot;

    // auto algo = adpt_imp_->getCurrentAlgorithm();
    //
    // if (algo == ImpedanceAlgorithm::ADAPTIVE) {
    //     force = arm_->CD.lambda * adpt_imp_->ap_.H.inverse() * (
    //         (-(arm_->tcp->actual->position - arm_->tcp->desired->position).array() *
    //             adpt_imp_->target_K_.array()).matrix()
    //         + (-(arm_->tcp->actual->vel - arm_->tcp->desired->vel).array() *
    //             adpt_imp_->target_Kv_.array()).matrix()
    //         + (-arm_->tcp->actual->vel.array() * adpt_imp_->target_D_.array()).matrix()
    //         + (arm_->tcp->actual->force - arm_->tcp->desired->force))
    //         - F_com - (arm_->tcp->actual->force - arm_->tcp->desired->force);
    // } else if (algo == ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT) {
    //     force = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get())
    //             - arm_->tcp->actual->force * 0.6;
    // } else if (algo == ImpedanceAlgorithm::FREE_DRAG ||
    //            algo == ImpedanceAlgorithm::TELE_LEADER_CONSTANT) {
    //     force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
    //         arm_->tcp->desired.get(), arm_->tcp->actual.get())
    //         - (arm_->tcp->actual->force - arm_->tcp->desired->force);
    // } else {
    //     force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
    //         arm_->tcp->desired.get(), arm_->tcp->actual.get())
    //         - arm_->tcp->actual->force;
    // }

    force = adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get());

    return force;
}

void ImpedanceExperimentBase::computeControlOutput() {
    IMP_command_force_ = computeImpedanceForce();

    command_torque_ = arm_->Jtcp.J().transpose() * IMP_command_force_;
    arm_->computeNullTorque();
    arm_->joint->commond->force = command_torque_ + arm_->nullTorqueCommand;
    arm_->getCommand();

    // 更新阻抗控制器
    adpt_imp_->update(arm_->tcp->desired.get(), arm_->tcp->actual.get(),
                      arm_->CD.lambda, arm_->Jtcp.J());
}

void ImpedanceExperimentBase::recordCommonData() {
    auto tempPose = arm_->tcp->actual->position.position_rpy();
    record_->pushEigen(record_tcp_actual_pose_, &tempPose, timeStamp_);
    record_->pushEigen(record_tcp_actual_vel_, &arm_->tcp->actual->vel, timeStamp_);
    record_->pushEigen(record_tcp_actual_force_, &arm_->tcp->actual->force, timeStamp_);

    auto tempPose2 = arm_->tcp->desired->position.position_rpy();
    record_->pushEigen(record_tcp_desired_pose_, &tempPose2, timeStamp_);
    record_->pushEigen(record_tcp_desired_vel_, &arm_->tcp->desired->vel, timeStamp_);
    record_->pushEigen(record_tcp_desired_force_, &arm_->tcp->desired->force, timeStamp_);

    record_->pushEigen(record_stiffness_, &adpt_imp_->K(), timeStamp_);
    record_->pushEigen(record_damping_, &adpt_imp_->D(), timeStamp_);
    // record_->pushEigen(record_Kv_, &adpt_imp_->Kv_, timeStamp_);
    // record_->pushEigen(record_imp_inertia_, &adpt_imp_->H(), timeStamp_);
    // record_->pushEigen(record_imp_inertia_66_, &adpt_imp_->target_H66_, timeStamp_);
    // record_->pushEigen(record_actual_inertia_66_, &arm_->CD.lambda, timeStamp_);
    // record_->pushEigen(record_tcp_command_torque_, &arm_->tcp->commond->force, timeStamp_);
}

bool ImpedanceExperimentBase::shouldContinue() const {
    return rclcpp::ok() && !arm_->stopFlag;
}

bool ImpedanceExperimentBase::hasEmergencyStop() const {
    return controlListener_->hasEmergencyStopRequest();
}

Eigen::Matrix<double, 7, 1> ImpedanceExperimentBase::getJointTorqueCommand() const {
    return command_torque_;
}

geometry_msgs::msg::PoseStamped ImpedanceExperimentBase::getTcpPoseMsg() const {
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = node_->get_clock()->now();
  msg.header.frame_id = "tcp";

  if (arm_) {
    Eigen::Matrix4d m = arm_->tcp->actual->position.T();
    const Eigen::Matrix3d rotation_matrix = m.topLeftCorner(3, 3);
    Eigen::Vector3d translation_vector = m.topRightCorner(3, 1);
    Eigen::Quaterniond quat(rotation_matrix);

    msg.pose.position.x = translation_vector[0];
    msg.pose.position.y = translation_vector[1];
    msg.pose.position.z = translation_vector[2];
    msg.pose.orientation.x = quat.x();
    msg.pose.orientation.y = quat.y();
    msg.pose.orientation.z = quat.z();
    msg.pose.orientation.w = quat.w();
  }

  return msg;
}

geometry_msgs::msg::WrenchStamped ImpedanceExperimentBase::getTcpVelocityMsg() const {
  geometry_msgs::msg::WrenchStamped msg;
  msg.header.stamp = node_->now();
  msg.header.frame_id = "tcp";
  msg.wrench.force.x = arm_->tcp->actual->vel[0];
  msg.wrench.force.y = arm_->tcp->actual->vel[1];
  msg.wrench.force.z = arm_->tcp->actual->vel[2];
  msg.wrench.torque.x = arm_->tcp->actual->vel[3];
  msg.wrench.torque.y = arm_->tcp->actual->vel[4];
  msg.wrench.torque.z = arm_->tcp->actual->vel[5];
  return msg;
}

geometry_msgs::msg::WrenchStamped ImpedanceExperimentBase::getTcpWrenchMsg() const {
    geometry_msgs::msg::WrenchStamped msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = "tcp";
    msg.wrench.force.x = arm_->tcp->actual->force[0];
    msg.wrench.force.y = arm_->tcp->actual->force[1];
    msg.wrench.force.z = arm_->tcp->actual->force[2];
    msg.wrench.torque.x = arm_->tcp->actual->force[3];
    msg.wrench.torque.y = arm_->tcp->actual->force[4];
    msg.wrench.torque.z = arm_->tcp->actual->force[5];
    return msg;
}

void ImpedanceExperimentBase::shutdown() {
    RCLCPP_WARN(node_->get_logger(), "Experiment controller shutdown");
    shutdownExperiment();
    arm_->stop();
}

void ImpedanceExperimentBase::publishRosTopics() {
  if (!tcp_pose_publisher_ || !tcp_velocity_publisher_ || !tcp_external_wrench_publisher_) {
    return;
  }

  // 发布 TCP 位姿
  auto pose_msg = getTcpPoseMsg();
  tcp_pose_publisher_->publish(pose_msg);

  // 发布 TCP 位姿
  auto vel_msg = getTcpVelocityMsg();
  tcp_velocity_publisher_->publish(vel_msg);

  // 发布外部力/力矩
  auto wrench_msg = getTcpWrenchMsg();
  tcp_external_wrench_publisher_->publish(wrench_msg);
}

void ImpedanceExperimentBase::handleControlStartup() {
  // 默认实现：基本的控制启动逻辑
  if (controlListener_->mode == 0 && controlListener_->control_active_) {
    std::cout << arm_->name <<": franka control active" << std::endl;
    if (generator_) {
      generator_->start_control_loop();
    }
    controlListener_->mode = 1;
    arm_->mode = 1;
  }
  else if (controlListener_->mode == 1 &&
           controlListener_->mode != 2 &&
           controlListener_->get_next_point_flag()) {
    trajectory_->simEnterKeyPress();
           }
  else if (controlListener_->mode == 1 &&
           controlListener_->external_control_active_) {
    std::cout << arm_->name << ": external control active" << std::endl;
    keyManager_->stop();
    controlListener_->mode = 2;
    arm_->mode = 2;
    external_target_pose_ = trajectory_->MPC_trajectory[0].pose.T();
           }
}


void ImpedanceExperimentBase::setExternaTargetPose(::Pose external_target_pose) {
  external_target_pose_ = external_target_pose;
  // std::cout << "external_target_pose_ " << external_target_pose_ << std::endl;
}

void ImpedanceExperimentBase::setExternaTargetVelocity(Eigen::Matrix<double, 6, 1> external_target_velocity) {
  external_target_velocity_ = external_target_velocity;
  // std::cout << "external_target_velocity_ " << external_target_velocity << std::endl;
}

void ImpedanceExperimentBase::setExternaTargetWrench(Eigen::Matrix<double, 6, 1> external_target_wrench) {
  external_target_wrench_ = external_target_wrench;
  // std::cout << "external_target_wrench_ " << external_target_wrench_ << std::endl;
}