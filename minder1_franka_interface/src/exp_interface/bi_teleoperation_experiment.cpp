// src/exp_interface/bi_teleoperation_experiment.cpp
#include "exp_interface/bi_teleoperation_experiment.h"

#include "exp_interface/experiment_factory.h"
#include "minder1_franka_interface/control_interfaces.hpp"
#include "minder1_franka_interface/utils.hpp"

bool BiTeleoperationExperiment::loadExperimentParameters() {
  controller_ =
      std::make_shared<TeleoperationExperimentController>(adpt_imp_, ros_rate_);
  controller_->loadConfigFromNode(node_);
  controller_->setVariableMode(VIC_algo_name_);

  if (!io_.configure(node_, "bi_teleoperation")) {
    RCLCPP_ERROR(node_->get_logger(),
                 "[BiTeleoperationExperiment] failed to configure IO");
    return false;
  }

  RCLCPP_INFO(node_->get_logger(),
              "[BiTeleoperationExperiment] Loaded, VIC_algo=%s, role=%s",
              VIC_algo_name_.c_str(), io_.role().c_str());
  return true;
}

bool BiTeleoperationExperiment::initializeExperiment() {
  keyManager_->addListener(trajectory_.get());
  keyManager_->addListener(controller_.get());

  controller_->setTrajectoryGenerator(trajectory_.get());
  controller_->setInitialPose(start_tcp_);

  trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);

  external_target_pose_ = arm_->tcp->actual->position.T();
  // 基类只 zero 了 external_target_wrench_，没初始化 velocity；leader 的 HIGH_CONSTANT
  // 分支会把它喂给 desired->vel，所以我们这里显式归零，避免在 peer/python 首次下发前
  // 使用未初始化内存。
  external_target_velocity_.setZero();
  external_target_wrench_.setZero();

  record_exp_state_ = record_->addDataFile(ns_ + "_bitele_state");
  record_exp_data_ = record_->addDataFile(ns_ + "_bitele_data");
  record_applied_K_ = record_->addDataFile(ns_ + "_bitele_applied_K");
  record_applied_D_ = record_->addDataFile(ns_ + "_bitele_applied_D");

  if (node_->has_parameter("Y_axis_bias")) {
    node_->get_parameter("Y_axis_bias", Y_axis_bias_);
  } else {
    node_->declare_parameter("Y_axis_bias", 0.0);
    node_->get_parameter("Y_axis_bias", Y_axis_bias_);
  }

  RCLCPP_INFO(node_->get_logger(), "[BiTeleoperationExperiment] Initialized");
  return true;
}

void BiTeleoperationExperiment::applyInboundOverrides() {
  applied_K_this_cycle_ = false;
  applied_D_this_cycle_ = false;

  const std::string& ap_pose = io_.applyPose();
  if (!ap_pose.empty()) {
    Eigen::Matrix4d T;
    if (io_.getPose(ap_pose, T)) {
      setExternaTargetPose(::Pose(T));
    }
  }

  const std::string& ap_vel = io_.applyVelocity();
  if (!ap_vel.empty()) {
    Eigen::Matrix<double, 6, 1> v;
    if (io_.getVector6(ap_vel, v)) {
      setExternaTargetVelocity(v);
    }
  }

  const std::string& ap_wrench = io_.applyWrench();
  if (!ap_wrench.empty()) {
    Eigen::Matrix<double, 6, 1> w;
    if (io_.getVector6(ap_wrench, w)) {
      setExternaTargetWrench(w);
    }
  }

  // K/D override 必须在 computeControlOutput 之前写入；这里是唯一安全窗口
  // （adpt_imp_->update() 每周期会用算法 params 覆盖 target_K_/target_D_）
  const std::string& ap_K = io_.applyStiffness();
  if (!ap_K.empty()) {
    Eigen::Matrix<double, 6, 1> K;
    if (io_.getVector6(ap_K, K)) {
      adpt_imp_->target_K_ = K;
      adpt_imp_->K() = K;
      last_applied_K_ = K;
      applied_K_this_cycle_ = true;
    }
  }
  const std::string& ap_D = io_.applyDamping();
  if (!ap_D.empty()) {
    Eigen::Matrix<double, 6, 1> D;
    if (io_.getVector6(ap_D, D)) {
      adpt_imp_->target_D_ = D;
      adpt_imp_->D() = D;
      last_applied_D_ = D;
      applied_D_this_cycle_ = true;
    }
  }
}

void BiTeleoperationExperiment::updateExperimentState() {
  Eigen::Vector3d position_error = arm_->tcp->actual->position.trans() -
                                   arm_->tcp->desired->position.trans();
  controlListener_->setPositionError(position_error);

  applyInboundOverrides();

  handleTrajectorySetup();

  bool trajectoryCompleted = false;
  if (controller_->needsTrajectoryTracking()) {
    trajectory_->updateMPCTrajectory();
    trajectoryCompleted = trajectory_->isFinished();
  }

  controller_->update(arm_->tcp->actual->position.T(),
                      arm_->tcp->actual->vel,
                      trajectoryCompleted);
}

void BiTeleoperationExperiment::handleControlStartup() {
  if (controlListener_->mode == 0 && controlListener_->control_active_) {
    std::cout << "[BiTeleoperationExperiment] Control active" << std::endl;
    if (generator_) {
      generator_->start_control_loop();
    }
    controlListener_->mode = 1;
    arm_->mode = 1;
  } else if (controlListener_->mode == 1 && controlListener_->mode != 2 &&
             controlListener_->get_next_point_flag()) {
    controller_->handleEvent(TeleoperationEvent::START);
    handleTrajectorySetup();
  } else if (controlListener_->mode == 1 &&
             controlListener_->external_control_active_) {
    std::cout << "[BiTeleoperationExperiment] External control active" << std::endl;
    controller_->handleEvent(TeleoperationEvent::START_TELEOPERATION);
    controlListener_->mode = 2;
    arm_->mode = 2;
    external_target_pose_ = trajectory_->MPC_trajectory[0].pose.T();
  }
}

void BiTeleoperationExperiment::handleTrajectorySetup() {
  if (controller_->shouldSetupInitTrajectory()) {
    Eigen::Matrix<double, 6, 1> Fr = Eigen::Matrix<double, 6, 1>::Zero();
    trajectory_->addTrajectory(::Pose(start_tcp_), 0.05, 1, 10, 0.5, 5, 50, Fr);
    trajectory_->simEnterKeyPress();
    trajectory_->mode_switch(arm_->tcp->actual->position, Trajectory_Mode::jog);
    controller_->clearSetupInitTrajectoryFlag();
  }
}

void BiTeleoperationExperiment::computeDesiredState() {
  TeleoperationState state = controller_->getCurrentState();

  switch (state) {
    case TeleoperationState::MOVING_TO_INIT:
      arm_->tcp->desired->position = trajectory_->MPC_trajectory[0].pose;
      arm_->tcp->desired->vel.setZero();
      break;

    case TeleoperationState::TELEOPERATION_RUNNING:
      if (arm_->mode == 2) {
        arm_->tcp->desired->position = external_target_pose_;
        arm_->tcp->desired->position.trans()[1] =
            arm_->tcp->desired->position.trans()[1] + Y_axis_bias_;
      } else {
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

Eigen::Matrix<double, 6, 1> BiTeleoperationExperiment::computeImpedanceForce() {
  Eigen::Matrix<double, 6, 1> imp_command_force;
  imp_command_force.setZero();

  ImpedanceAlgorithm algo = adpt_imp_->getCurrentAlgorithm();

  if (algo == ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT) {
    imp_command_force =
        adpt_imp_->KDForce(arm_->tcp->desired.get(), arm_->tcp->actual.get()) -
        arm_->tcp->actual->force * 0.6;

  } else if (algo == ImpedanceAlgorithm::FREE_DRAG ||
             algo == ImpedanceAlgorithm::TELE_LEADER_CONSTANT) {
    imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
                                              arm_->tcp->desired.get(),
                                              arm_->tcp->actual.get()) -
                        arm_->tcp->actual->force;

  } else if (algo == ImpedanceAlgorithm::ADAPTIVE) {
    Eigen::Matrix<double, 6, 1> F_com;
    F_com.setZero();
    F_com.head(3) = adpt_imp_->ap_.e.trans * adpt_imp_->ap_.F_com.trans /
                    adpt_imp_->ap_.e_norm.trans;
    F_com.tail(3) =
        adpt_imp_->ap_.e.rot * adpt_imp_->ap_.F_com.rot / adpt_imp_->ap_.e_norm.rot;

    arm_->tcp->desired->force = -external_target_wrench_;
    arm_->tcp->desired->vel = external_target_velocity_;

    imp_command_force =
        arm_->CD.lambda * adpt_imp_->HInverseMatrix() *
            ((-(arm_->tcp->actual->position - arm_->tcp->desired->position)
                  .array() *
              adpt_imp_->target_K_.array())
                 .matrix() +
             (-(arm_->tcp->actual->vel - arm_->tcp->desired->vel).array() *
              adpt_imp_->target_Kv_.array())
                 .matrix() +
             (-arm_->tcp->actual->vel.array() * adpt_imp_->target_D_.array())
                 .matrix() +
             (arm_->tcp->actual->force - arm_->tcp->desired->force)) -
        (arm_->tcp->actual->force - arm_->tcp->desired->force) - F_com +
        external_target_wrench_;

  } else if (algo == ImpedanceAlgorithm::HIGH_CONSTANT) {
    arm_->tcp->desired->force = -external_target_wrench_;
    arm_->tcp->desired->vel = external_target_velocity_;

    imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
                                              arm_->tcp->desired.get(),
                                              arm_->tcp->actual.get()) -
                        (arm_->tcp->actual->force - arm_->tcp->desired->force) +
                        external_target_wrench_;

  } else {
    // CONSTANT 或其它
    imp_command_force = arm_->CD.lambda * adpt_imp_->estimateActAcc(
                                              arm_->tcp->desired.get(),
                                              arm_->tcp->actual.get()) -
                        arm_->tcp->actual->force;
  }

  return imp_command_force;
}

void BiTeleoperationExperiment::publishOutbound(const rclcpp::Time& stamp) {
  for (const auto& ch : io_.outbound()) {
    if (ch.type == BiTeleoperationIO::ChannelType::POSE) {
      if (ch.source == "actual_position") {
        io_.publishPose(ch.name, arm_->tcp->actual->position.T(), stamp);
      } else {
        RCLCPP_WARN_ONCE(node_->get_logger(),
                         "[BiTeleoperationExperiment] outbound '%s' source '%s' "
                         "not supported for pose",
                         ch.name.c_str(), ch.source.c_str());
      }
    } else {
      Eigen::Matrix<double, 6, 1> v;
      if (ch.source == "actual_velocity") {
        v = arm_->tcp->actual->vel;
      } else if (ch.source == "actual_force") {
        v = arm_->tcp->actual->force;
      } else if (ch.source == "param_stiffness") {
        v = adpt_imp_->K();
      } else if (ch.source == "param_damping") {
        v = adpt_imp_->D();
      } else {
        RCLCPP_WARN_ONCE(node_->get_logger(),
                         "[BiTeleoperationExperiment] outbound '%s' source '%s' "
                         "not supported for vec6",
                         ch.name.c_str(), ch.source.c_str());
        continue;
      }
      io_.publishVector6(ch.name, v, stamp);
    }
  }
}

void BiTeleoperationExperiment::publishRosTopics() {
  // 维持基类的 3 个 publisher（与现有 ros_qt_node / 上层一致）
  ImpedanceExperimentBase::publishRosTopics();
  // 再发布新增 outbound channels
  publishOutbound(node_->get_clock()->now());
}

void BiTeleoperationExperiment::recordExperimentData() {
  int temp_state = static_cast<int>(controller_->getCurrentState());
  int temp_mode = controlListener_->mode;

  const auto& data = controller_->getData();
  double duration = data.experimentDuration;
  int running = data.isRunning ? 1 : 0;

  record_->pushData(record_exp_state_, timeStamp_, &temp_mode, &temp_state);

  double error_trans =
      (arm_->tcp->actual->position.trans() - arm_->tcp->desired->position.trans())
          .norm();
  double error_rot =
      (arm_->tcp->actual->position.rot() - arm_->tcp->desired->position.rot())
          .norm();
  double vel_trans = arm_->tcp->actual->vel.head(3).norm();
  double vel_rot = arm_->tcp->actual->vel.tail(3).norm();
  double force_trans = arm_->tcp->actual->force.head(3).norm();
  double force_rot = arm_->tcp->actual->force.tail(3).norm();
  double power_trans =
      arm_->tcp->actual->vel.head(3).transpose() * arm_->tcp->actual->force.head(3);
  double power_rot =
      arm_->tcp->actual->vel.tail(3).transpose() * arm_->tcp->actual->force.tail(3);

  record_->pushData(
      record_exp_data_, timeStamp_, &duration, &running, &error_trans, &vel_trans,
      &force_trans, &power_trans, &adpt_imp_->ap_.H_n.trans,
      &adpt_imp_->ap_.Kp.trans, &adpt_imp_->ap_.D.trans, &adpt_imp_->ap_.Kv.trans,
      &error_rot, &vel_rot, &force_rot, &power_rot, &adpt_imp_->ap_.H_n.rot,
      &adpt_imp_->ap_.Kp.rot, &adpt_imp_->ap_.D.rot, &adpt_imp_->ap_.Kv.rot,
      &adpt_imp_->ap_.F_com.trans, &adpt_imp_->ap_.F_com.rot);

  int applied_K_flag = applied_K_this_cycle_ ? 1 : 0;
  int applied_D_flag = applied_D_this_cycle_ ? 1 : 0;
  record_->pushData(record_applied_K_, timeStamp_, &applied_K_flag,
                    &last_applied_K_(0), &last_applied_K_(1), &last_applied_K_(2),
                    &last_applied_K_(3), &last_applied_K_(4), &last_applied_K_(5));
  record_->pushData(record_applied_D_, timeStamp_, &applied_D_flag,
                    &last_applied_D_(0), &last_applied_D_(1), &last_applied_D_(2),
                    &last_applied_D_(3), &last_applied_D_(4), &last_applied_D_(5));
}

void BiTeleoperationExperiment::shutdownExperiment() {
  RCLCPP_INFO(node_->get_logger(), "[BiTeleoperationExperiment] Shutdown");
  if (keyManager_) {
    keyManager_->stop();
  }
  controller_.reset();
}

namespace {
struct BiTeleopRegistrar {
  BiTeleopRegistrar() {
    ExperimentFactory::instance().registerExperiment(
        "bi_teleoperation",
        []() { return std::make_shared<BiTeleoperationExperiment>(); });
  }
};
static const BiTeleopRegistrar bi_teleop_registrar;
}  // namespace
