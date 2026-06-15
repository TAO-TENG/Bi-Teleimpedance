// impedance_experiment_base.hpp
#pragma once

#include "exp_interface/experiment_controller_base.h"
#include "imp/variable_imp.h"
#include "robot_kit/mpic_trajectory.h"
#include "robot_kit/key_detect.h"
#include "robot_kit/common_tools.h"
#include <franka_model/franka_bringup.h>
#include "biceps_curl/arm_sync.h"
#include "qt/ros_qt_sub_pub.h"

// 阻抗控制实验的通用基类
class ImpedanceExperimentBase : public ExperimentControllerBase {
public:

  // 键盘管理
  std::unique_ptr<KeyManager> keyManager_;

    ImpedanceExperimentBase() = default;
    virtual ~ImpedanceExperimentBase() = default;

    bool initialize(
        rclcpp::Node* node,
        Franka* arm,
        const std::string& arm_id,
        double ros_rate) override;

    void update() override;
    void shutdown() override;

    bool shouldContinue() const override;
    Eigen::Matrix<double, 7, 1> getJointTorqueCommand() const override;
    geometry_msgs::msg::PoseStamped getTcpPoseMsg() const override;
    geometry_msgs::msg::WrenchStamped getTcpVelocityMsg() const override;
    geometry_msgs::msg::WrenchStamped getTcpWrenchMsg() const override;
    bool hasEmergencyStop() const override;

  void setExternaTargetPose(::Pose external_target_pose);

  void setExternaTargetWrench(Eigen::Matrix<double, 6, 1> external_target_wrench);

  void setExternaTargetVelocity(Eigen::Matrix<double, 6, 1> external_target_velocity);

protected:
    // ========== 子类需要实现的虚函数 ==========

    // 加载实验特定参数
    virtual bool loadExperimentParameters() = 0;

    // 初始化实验特定组件
    virtual bool initializeExperiment() = 0;

    // 实验状态更新（每个周期调用）
    virtual void updateExperimentState() = 0;

    // 计算期望位姿和速度
    virtual void computeDesiredState() = 0;

    // 计算阻抗力（可以覆盖默认实现）
    virtual Eigen::Matrix<double, 6, 1> computeImpedanceForce();

    // 记录实验特定数据
    virtual void recordExperimentData() = 0;

    // 实验特定的关闭逻辑
    virtual void shutdownExperiment() {}

    virtual void handleControlStartup();
    // ========== 工具函数 ==========

    void declareCommonParameters();
    void loadCommonParameters();
    void initializeCommonComponents();
    void initializeRecording();
    void updateCommonState();
    void computeControlOutput();
    void recordCommonData();
    virtual void publishRosTopics();

protected:
  // 新增虚函数，供子类重写

    // ========== 通用成员变量 ==========

    // 阻抗控制器
    std::shared_ptr<VariableImpedance<6>> adpt_imp_;

    // 轨迹生成器
    std::unique_ptr<Cartesian_Trajectory> trajectory_;


    // 控制节点监听器
    std::unique_ptr<ControlNode> controlListener_;

    // 双臂同步
    std::unique_ptr<ArmSync> sync_;
    bool sync_started_ = false;

    // 记录模块
    std::unique_ptr<Record> record_;
    Record::Time_Stamp timeStamp_;

    // 记录句柄
    Record::File_Handle record_tcp_actual_pose_;
    Record::File_Handle record_tcp_actual_vel_;
    Record::File_Handle record_tcp_actual_force_;
    Record::File_Handle record_tcp_desired_pose_;
    Record::File_Handle record_tcp_desired_vel_;
    Record::File_Handle record_tcp_desired_force_;
    Record::File_Handle record_stiffness_;
    Record::File_Handle record_damping_;
    Record::File_Handle record_Kv_;
    Record::File_Handle record_imp_inertia_;
    Record::File_Handle record_imp_inertia_66_;
    Record::File_Handle record_actual_inertia_66_;
    Record::File_Handle record_tcp_command_torque_;

    // 参数
    std::vector<double> stiffness_tcp_;
    std::vector<double> damping_tcp_;
    std::vector<double> inertia_tcp_;
    Eigen::Matrix4d start_tcp_;
    Eigen::Matrix4d end_tcp_;
    std::string VIC_algo_name_;
    std::string record_folder_;
    std::string ns_;  // namespace

    // 状态
    Eigen::Matrix<double, 7, 1> command_torque_;
    Eigen::Matrix<double, 6, 1> IMP_command_force_;
    ::Pose external_target_pose_;
    Eigen::Matrix<double, 6, 1> external_target_velocity_;
    Eigen::Matrix<double, 6, 1> external_target_wrench_;

    bool varibale_impedance_active_ = false;
    int loop_counter_ = 0;
};