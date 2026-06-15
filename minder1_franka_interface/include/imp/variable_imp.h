//
// Created by clover on 2/5/26.
//

#ifndef ROS2_WS_VARIABLE_IMP_H
#define ROS2_WS_VARIABLE_IMP_H


#include "imp_controller.h"
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <functional>
#include <algorithm>
#include <unordered_map>
#include <Eigen/Dense>
#include <math/exp_spline.hpp>
#include <math/inertia_projection.hpp>

// 算法类型枚举
enum class ImpedanceAlgorithm {
  CONSTANT,
  HIGH_CONSTANT,
  FREE_DRAG,
  ADAPTIVE,
  TELE_LEADER_CONSTANT,
  TELE_FOLLOWER_CONSTANT,
};

// 字符串到枚举的映射
inline ImpedanceAlgorithm stringToAlgorithm(const std::string& name) {
  static const std::unordered_map<std::string, ImpedanceAlgorithm> map = {
    {"constant", ImpedanceAlgorithm::CONSTANT},
    {"CONSTANT", ImpedanceAlgorithm::CONSTANT},
    {"high_constant", ImpedanceAlgorithm::HIGH_CONSTANT},
    {"HIGH_CONSTANT", ImpedanceAlgorithm::HIGH_CONSTANT},
    {"free_drag", ImpedanceAlgorithm::FREE_DRAG},
    {"FREE_DRAG", ImpedanceAlgorithm::FREE_DRAG},
    {"tele_leader_constant", ImpedanceAlgorithm::TELE_LEADER_CONSTANT},
    {"TELE_LEADER_CONSTANT", ImpedanceAlgorithm::TELE_LEADER_CONSTANT},
    {"tele_follower_constant", ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT},
    {"TELE_FOLLOWER_CONSTANT", ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT},
    {"adaptive", ImpedanceAlgorithm::ADAPTIVE},
    {"ADAPTIVE", ImpedanceAlgorithm::ADAPTIVE},
  };

  auto it = map.find(name);
  if (it != map.end()) {
    return it->second;
  }
  return ImpedanceAlgorithm::CONSTANT;  // 默认返回CONSTANT
}

// 枚举到字符串的映射
inline std::string algorithmToString(ImpedanceAlgorithm algo) {
  switch (algo) {
  case ImpedanceAlgorithm::CONSTANT:
    return "constant";
  case ImpedanceAlgorithm::HIGH_CONSTANT:
    return "high_constant";
  case ImpedanceAlgorithm::FREE_DRAG:
    return "free_drag";
  case ImpedanceAlgorithm::TELE_LEADER_CONSTANT:
    return "tele_leader_constant";
  case ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT:
    return "tele_follower_constant";
  case ImpedanceAlgorithm::ADAPTIVE:
    return "adaptive";
  default:
    return "unknown";
  }
}

// 恒定阻抗参数
struct ConstantImpedanceParams {
  Eigen::Matrix<double, 6, 1> stiffness;
  Eigen::Matrix<double, 6, 1> damping;
  Eigen::Matrix<double, 6, 1> inertia;
  Eigen::Matrix<double, 6, 6> inertia_66;
};


template<typename T>
struct CartesianImpedanceData {
  T trans;
  T rot;

  // 提供统一的迭代接口
  auto components() {
    return std::array<std::reference_wrapper<T>, 2>{
      trans, rot
    };
  }

  // const 版本
  auto components() const {
    return std::array<std::reference_wrapper<const T>, 2>{
      trans, rot
    };
  }

  // 通过索引访问 (0=trans, 1=rot)
  T& operator[](size_t idx) {
    return (idx == 0) ? trans : rot;
  }

  const T& operator[](size_t idx) const {
    return (idx == 0) ? trans : rot;
  }

  // 获取组件数量（总是2）
  constexpr size_t numComponents() const { return 2; }

  // 获取组件名称
  std::string componentName(size_t idx) const {
    return (idx == 0) ? "trans" : "rot";
  }
};

// 自适应阻抗参数
struct AdaptiveImpedanceParams {

  // stiffness
  CartesianImpedanceData<double>  Kp_e0;
  CartesianImpedanceData<std::vector<double>> ei_K;

  CartesianImpedanceData<double> Kp_min_tsk;
  Eigen::Matrix<double, 7, 1> tau_err_rbt;
  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> F_max_tsk;
  Eigen::Matrix<double, 7, 7> Kp_max_joint;

  CartesianImpedanceData<double>  a_f;
  CartesianImpedanceData<double>  a_s;
  CartesianImpedanceData<double>  a;

  // inertia
  CartesianImpedanceData<double> H_des;
  CartesianImpedanceData<double> Kf_rbt_max;
  CartesianImpedanceData<std::vector<double>> dxi_H;
  CartesianImpedanceData<double> F_scale;
  double alpha;
  double beta;

  // damping
  Eigen::Matrix<double, 7, 7> Kv_max_joint;
  Eigen::Matrix<double, 7, 7> D_max_joint;

  // NOT NEED INIT ( STATE PARAMETER)

  // stiffness
  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> e;
  CartesianImpedanceData<double> e_norm;
  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> Fext;
  CartesianImpedanceData<double> Fext_norm;
  CartesianImpedanceData<double> Kp_min_ctrl;
  Eigen::Matrix<double, 6, 6> Kp_max_Cart;
  CartesianImpedanceData<double> Kp_max_ctrl;

  CartesianImpedanceData<double> F_com;
  CartesianImpedanceData<double> F_flt;
  CartesianImpedanceData<double> F_com_max;

  CartesianImpedanceData<double> delta_Kp;
  CartesianImpedanceData<double> delta_e0_K;

  // inertia
  CartesianImpedanceData<double> Kf_max_ctrl;
  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> F_acc_hat;
  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> F_acc_hat_norm;

  CartesianImpedanceData<double> Kf;
  CartesianImpedanceData<double> delta_Kf;
  CartesianImpedanceData<double> M_n;
  CartesianImpedanceData<double> H_n;
  

  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> de;
  CartesianImpedanceData<double> de_norm;

  CartesianImpedanceData<Eigen::Matrix<double, 3, 1>> dx;
  CartesianImpedanceData<double> dx_norm;

  Eigen::Matrix<double, 6, 6> Kv_max_Cart;
  Eigen::Matrix<double, 6, 6> D_max_Cart;
  CartesianImpedanceData<double> Kv_max;
  CartesianImpedanceData<double> D_max;

  CartesianImpedanceData<double> delta_dx0_H;

  // damping
  CartesianImpedanceData<double> D_com;

  // robot
  CartesianImpedanceData<Eigen::Matrix<double, 3, 3>> M;
  CartesianImpedanceData<Eigen::Matrix<double, 3, 7>> J;
  CartesianImpedanceData<Eigen::Matrix<double, 7, 3>> J_pinv;

  // impedance
  CartesianImpedanceData<double> Kp;
  CartesianImpedanceData<double> Kv;
  CartesianImpedanceData<double> D;
  Eigen::Matrix<double, 6, 6> H;
};

// 安全限制参数结构体
struct SafetyLimits {
  Eigen::Matrix<double, 6, 1> max_force;
  Eigen::Matrix<double, 6, 1> max_position_error;
  Eigen::Matrix<double, 6, 1> collision_threshold;

  Eigen::Matrix<double, 6, 1> stiffness_min;
  Eigen::Matrix<double, 6, 1> stiffness_max;
  Eigen::Matrix<double, 6, 1> damping_min;
  Eigen::Matrix<double, 6, 1> damping_max;
  Eigen::Matrix<double, 6, 1> inertia_min;
  Eigen::Matrix<double, 6, 1> inertia_max;

  Eigen::Matrix<double, 6, 1> stiffness_rate_limit;
  Eigen::Matrix<double, 6, 1> damping_rate_limit;
  Eigen::Matrix<double, 6, 1> inertia_rate_limit;
};


template<size_t N = 6>
class VariableImpedance: public Impedance<N> {
public:
  using VectorXd = Eigen::Matrix<double, N, 1>;

  VectorXd Kv_;

  VariableImpedance()
    : current_algorithm_(ImpedanceAlgorithm::CONSTANT)
    , is_initialized_(false)
    , ctrl_period_(0.001)  // 默认1ms
  {
    prev_K_ = prev_D_ = prev_H_ = VectorXd::Zero();
  }

  /**
   * @brief 从ROS2节点加载YAML参数
   * @param node ROS2节点指针
   * @param prefix 参数前缀，默认为 "variable_impedance"
   */
  void loadParameters(rclcpp::Node* node, const std::string& prefix = "variable_impedance")
  {
    // 加载恒定阻抗参数
    loadConstantParams(node, prefix + ".constant");

    // 加载High恒定阻抗参数
    loadHighConstantParams(node, prefix + ".high_constant");

    // 加载恒定阻抗参数
    loadFreeDragParams(node, prefix + ".free_drag");

    // 加载Leader阻抗参数
    loadTeleLeaderParams(node, prefix + ".tele_leader_constant");

    // 加载Follower阻抗参数
    loadTeleFollowerParams(node, prefix + ".tele_follower_constant");

    // 加载自适应阻抗参数
    loadAdaptiveParams(node, prefix + ".adaptive");

    // 加载安全限制参数
    loadSafetyParams(node, prefix + ".safety");

    // 初始化为恒定阻抗
    initializeAsConstant();

    is_initialized_ = true;

    RCLCPP_INFO(node->get_logger(), "VariableImpedance parameters loaded successfully");
  }

  /**
   * @brief 设置控制周期
   * @param period 控制周期(秒)
   */
  void setControlPeriod(double period)
  {
    ctrl_period_ = period;
  }

  /**
   * @brief 切换到指定算法
   * @param algorithm 目标算法
   */
  void switchAlgorithm(ImpedanceAlgorithm algorithm)
  {
    if (current_algorithm_ == algorithm) {
      return;
    }

    current_algorithm_ = algorithm;

    switch (algorithm) {
      case ImpedanceAlgorithm::CONSTANT:

        target_K_ = constant_params_.stiffness;
        target_Kv_.fill(0);
        target_D_ = constant_params_.damping;
        target_H_ = constant_params_.inertia;
        break;

      case ImpedanceAlgorithm::HIGH_CONSTANT:

        target_K_ = high_constant_params_.stiffness;
        target_Kv_.fill(0);
        target_D_ = high_constant_params_.damping;
        target_H_ = high_constant_params_.inertia;
        break;

      case ImpedanceAlgorithm::FREE_DRAG:
        target_K_ = free_drag_params_.stiffness;
        target_Kv_.fill(0);
        target_D_ = free_drag_params_.damping;
        target_H_ = free_drag_params_.inertia;
      break;

    case ImpedanceAlgorithm::TELE_LEADER_CONSTANT:

      target_K_ = tele_leader_params_.stiffness;
      target_Kv_.fill(0);
      target_D_ = tele_leader_params_.damping;
      target_H_ = tele_leader_params_.inertia;
      break;

    case ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT:

      target_K_ = tele_follower_params_.stiffness;
      target_Kv_.fill(0);
      target_D_ = tele_follower_params_.damping;
      target_H_ = tele_follower_params_.inertia;
      break;

    case ImpedanceAlgorithm::ADAPTIVE:
      // 切换到自适应时，重置为初始值
      target_K_.head(3).fill(ap_.Kp_min_tsk.trans);
      target_K_.tail(3).fill(ap_.Kp_min_tsk.rot);
      target_Kv_.fill(0);
      target_Kv_.fill(0);
      target_D_.head(3).fill(2 * std::sqrt(ap_.H_des.trans * ap_.Kp_min_tsk.trans));
      target_D_.tail(3).fill(2 * std::sqrt(ap_.H_des.rot * ap_.Kp_min_tsk.rot));
      target_H_.head(3).fill(ap_.H_des.trans);
      target_H_.tail(3).fill(ap_.H_des.rot);
      target_H66_ = target_H_.asDiagonal();
      break;
    }

  }

  /**
 * @brief 通过字符串切换算法
 * @param algorithm_name 算法名称字符串
 */
  void switchAlgorithm(const std::string& algorithm_name)
  {
    switchAlgorithm(stringToAlgorithm(algorithm_name));
  }

  /**
   * @brief 切换到恒定阻抗
   */
  void switchToConstant()
  {
    switchAlgorithm(ImpedanceAlgorithm::CONSTANT);
  }

  /**
   * @brief 切换到高刚度恒定阻抗
   */
  void switchToHighConstant()
  {
    switchAlgorithm(ImpedanceAlgorithm::HIGH_CONSTANT);
  }

  /**
   * @brief 切换到自由拖动模式
   */
  void switchToFreeDrag()
  {
    switchAlgorithm(ImpedanceAlgorithm::FREE_DRAG);
  }

  /**
 * @brief 切换到自由拖动模式
 */
  void switchToTeleLeader()
  {
    switchAlgorithm(ImpedanceAlgorithm::TELE_LEADER_CONSTANT);
  }

  /**
* @brief 切换到自由拖动模式
*/
  void switchToTeleFollower()
  {
    switchAlgorithm(ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT);
  }

  /**
   * @brief 切换到自适应阻抗
   */
  void switchToAdaptive()
  {
    switchAlgorithm(ImpedanceAlgorithm::ADAPTIVE);
  }


  /**
   * @brief 每个控制周期调用，更新并获取当前阻抗参数
   * @param position_error 位置误差 (actual - desired)
   * @param velocity_error 速度误差 (actual - desired)
   * @param force_error 力误差 (actual - desired)
   * @return 当前Impedance对象的引用
   */
  Impedance<N>& update(const VectorXd& position_error,
                       const VectorXd& velocity_error = VectorXd::Zero(),
                       const VectorXd& force_error = VectorXd::Zero())
  {
    // 保存前一周期的值
    prev_K_ = Impedance<N>::K_;
    prev_D_ = Impedance<N>::D_;
    prev_H_ = Impedance<N>::H_;

    // 根据当前算法计算目标阻抗
    switch (current_algorithm_) {
      case ImpedanceAlgorithm::CONSTANT:
        computeConstantImpedance();
        break;

      case ImpedanceAlgorithm::HIGH_CONSTANT:
        computeHighConstantImpedance();
        break;

      case ImpedanceAlgorithm::FREE_DRAG:
        computeFreeFragImpedance();
        break;

      case ImpedanceAlgorithm::TELE_LEADER_CONSTANT:
        computeTeleLeaderImpedance();
        break;

      case ImpedanceAlgorithm::TELE_FOLLOWER_CONSTANT:
        computeTeleFollowerImpedance();
        break;

    }

    // 应用变化率限制
    applyRateLimits();

    // 应用安全限制
    applySafetyLimits();

    return *this;
  }


  /**
* @brief 计算自适应阻抗
* 基于位置误差动态调整刚度, 阻尼, inertia
**/
  // 假设 T 是 RobotState
  Impedance<N>& update(
      State_Cartesian* desiredState_,
      State_Cartesian* actualState_,
      Eigen::Matrix<double, N, N> M_,
      Eigen::Matrix<double, N, 7> J_) {
    if (current_algorithm_ == ImpedanceAlgorithm::ADAPTIVE) {
      // 保存前一周期的值
      prev_K_ = Impedance<N>::K_;
      prev_D_ = Impedance<N>::D_;
      prev_H_ = Impedance<N>::H_;
      computeAdaptiveImpedance(desiredState_, actualState_, M_, J_);
    }else {
      return update(actualState_->position - desiredState_->position,
        actualState_->vel - desiredState_->vel,
        actualState_->force - desiredState_->force);
    }
    return *this;
  }

  /**
   * @brief 简化版update，仅需位置误差
   */
  Impedance<N>& update(const VectorXd& position_error)
  {
    return update(position_error, VectorXd::Zero(), VectorXd::Zero());
  }

  /**
   * @brief 无参数更新（用于恒定阻抗模式）
   */
  Impedance<N>& update()
  {
    return update(VectorXd::Zero(), VectorXd::Zero(), VectorXd::Zero());
  }

  /**
   * @brief 获取当前算法类型
   */
  ImpedanceAlgorithm getCurrentAlgorithm() const
  {
    return current_algorithm_;
  }

  /**
   * @brief 检测是否发生碰撞
   */
  bool isCollisionDetected(const VectorXd& force) const
  {
    for (size_t i = 0; i < N; ++i) {
      if (std::abs(force[i]) > safety_limits_.collision_threshold[i]) {
        return true;
      }
    }
    return false;
  }

  /**
   * @brief 检测位置误差是否超限
   */
  bool isPositionErrorExceeded(const VectorXd& position_error) const
  {
    for (size_t i = 0; i < N; ++i) {
      if (std::abs(position_error[i]) > safety_limits_.max_position_error[i]) {
        return true;
      }
    }
    return false;
  }

  /**
   * @brief 获取安全限制参数
   */
  const SafetyLimits& getSafetyLimits() const
  {
    return safety_limits_;
  }

  /**
   * @brief 重置到初始状态
   */
  void reset()
  {
    initializeAsConstant();
  }

  /**
   * @brief 打印当前状态
   */
  void printStatus(std::ostream& out = std::cout) const
  {
    out << "=== VariableImpedance Status ===" << std::endl;
    out << "Algorithm: " << getCurrentAlgorithmName() << std::endl;
    out << "K: " << Impedance<N>::K_.transpose() << std::endl;
    out << "D: " << Impedance<N>::D_.transpose() << std::endl;
    out << "H: " << Impedance<N>::H_.transpose() << std::endl;
  }

public:
  AdaptiveImpedanceParams ap_;

  // 目标值（用于平滑过渡）
  VectorXd target_K_;
  VectorXd target_D_;
  VectorXd target_H_;
  VectorXd target_Kv_;
  Eigen::Matrix<double,6,6> target_H66_;

private:
  // 当前算法
  ImpedanceAlgorithm current_algorithm_;

  // 参数
  ConstantImpedanceParams constant_params_;
  ConstantImpedanceParams high_constant_params_;
  ConstantImpedanceParams free_drag_params_;
  ConstantImpedanceParams tele_leader_params_;
  ConstantImpedanceParams tele_follower_params_;

  SafetyLimits safety_limits_;



  // 前一周期的值
  VectorXd prev_K_;
  VectorXd prev_D_;
  VectorXd prev_H_;
  VectorXd prev_Kv_;
  Eigen::Matrix<double,6,6> prev_H66_;

  // 状态标志
  bool is_initialized_;
  double ctrl_period_;

  /**
   * @brief 从vector加载到Eigen向量
   */

  VectorXd loadVector6d(rclcpp::Node* node, const std::string& param_name,
                        const std::vector<double>& default_val)
  {
    std::vector<double> values = node->declare_parameter<std::vector<double>>(param_name, default_val);

    if (values.size() != 6) {
      RCLCPP_WARN(node->get_logger(),
                  "Parameter %s should have 6 values, got %zu. Using default.",
                  param_name.c_str(), values.size());
      values = default_val;
    }

    Eigen::Matrix<double, 6, 1> result;
    for (int i = 0; i < 6; ++i) {
      result(i) = values[i];
    }
    return result;
  }


  template<int M>
  Eigen::Matrix<double, M, 1> loadVector(
      rclcpp::Node* node,
      const std::string& param_name,
      const std::vector<double>& default_val)
  {
    std::vector<double> values = node->declare_parameter<std::vector<double>>(
        param_name, default_val);

    if (values.size() != M) {
      RCLCPP_WARN(node->get_logger(),
                  "Parameter '%s' should have %d values, got %zu. Using default.",
                  param_name.c_str(), M, values.size());
      values = default_val;
    }

    // 再次检查default_val大小
    if (values.size() != M) {
      RCLCPP_ERROR(node->get_logger(),
                   "Default value size (%zu) doesn't match template size (%d) for '%s'. Filling with zeros.",
                   values.size(), M, param_name.c_str());
      values.resize(M, 0.0);
    }

    return Eigen::Map<const Eigen::Matrix<double, M, 1>>(values.data());
  }




  /**
 * @brief 从 YAML 加载单个 double 值的 CartesianImpedanceData
 * 期望格式: [trans_value, rot_value] (2个值)
 */
CartesianImpedanceData<double> loadCartesianDouble(
    rclcpp::Node* node,
    const std::string& param_name,
    const std::vector<double>& default_values)
{
  CartesianImpedanceData<double> result;

  std::vector<double> values = node->declare_parameter<std::vector<double>>(param_name, default_values);

  if (values.size() != 2) {
    RCLCPP_WARN(node->get_logger(),
                "Parameter %s should have 2 values [trans, rot], got %zu. Using default.",
                param_name.c_str(), values.size());
    values = default_values;
  }

  result.trans = values[0];  // 平动值
  result.rot = values[1];    // 转动值

  return result;
}

  /**
 * @brief 从 YAML 加载单个 double 参数
 * @param node ROS2 节点指针
 * @param param_name 参数名称
 * @param default_value 默认值
 * @return double 参数值
 */
  double loadDouble(
      rclcpp::Node* node,
      const std::string& param_name,
      double default_value)
  {
    double value = node->declare_parameter<double>(param_name, default_value);

    RCLCPP_INFO(node->get_logger(),
                "Loaded parameter '%s': %.6f",
                param_name.c_str(), value);

    return value;
  }


  /**
 * @brief 从 YAML 加载 std::vector<double> 类型的 CartesianImpedanceData
 *
 * 期望格式（展平）: [trans_v1, trans_v2, trans_v3, rot_v1, rot_v2, rot_v3]
 *
 * @param node ROS2节点指针
 * @param param_name 参数名称
 * @param default_trans 平移部分默认值（通常3个元素）
 * @param default_rot 旋转部分默认值（通常3个元素）
 * @return CartesianImpedanceData<std::vector<double>> 包含trans和rot向量
 */
  CartesianImpedanceData<std::vector<double>> loadCartesianVectorDouble(
      rclcpp::Node* node,
      const std::string& param_name,
      const std::vector<double>& default_trans,
      const std::vector<double>& default_rot)
  {
    CartesianImpedanceData<std::vector<double>> result;

    // 构造默认值（展平格式）
    std::vector<double> default_combined;
    default_combined.reserve(default_trans.size() + default_rot.size());
    default_combined.insert(default_combined.end(), default_trans.begin(), default_trans.end());
    default_combined.insert(default_combined.end(), default_rot.begin(), default_rot.end());

    // 读取参数
    std::vector<double> values = node->declare_parameter<std::vector<double>>(
        param_name, default_combined);

    size_t trans_size = default_trans.size();
    size_t rot_size = default_rot.size();
    size_t expected_size = trans_size + rot_size;

    // 检查尺寸
    if (values.size() != expected_size) {
      RCLCPP_WARN(node->get_logger(),
                  "Parameter '%s' should have %zu values (%zu trans + %zu rot), got %zu. Using default.",
                  param_name.c_str(), expected_size, trans_size, rot_size, values.size());
      values = default_combined;
    }

    // 分割为 trans 和 rot
    result.trans.assign(values.begin(), values.begin() + trans_size);
    result.rot.assign(values.begin() + trans_size, values.begin() + trans_size + rot_size);

    return result;
  }


/**
 * @brief 从对角元素向量加载 7x7 对角矩阵
 */
Eigen::Matrix<double, 7, 7> loadDiagonalMatrix7x7(
    rclcpp::Node* node,
    const std::string& param_name,
    const std::vector<double>& default_diag)
{
  std::vector<double> diag = node->declare_parameter<std::vector<double>>(
      param_name, default_diag);

  if (diag.size() != 7) {
    RCLCPP_WARN(node->get_logger(),
                "Parameter '%s' should have 7 diagonal values, got %zu. Using default.",
                param_name.c_str(), diag.size());
    diag = default_diag;
  }

  return Eigen::Matrix<double, 7, 7>(Eigen::DiagonalMatrix<double, 7>(
      Eigen::Map<Eigen::Matrix<double, 7, 1>>(diag.data())));
}


  /**
   * @brief 加载恒定阻抗参数
   */
  void loadConstantParams(rclcpp::Node* node, const std::string& prefix)
  {
    std::vector<double> default_stiffness = {300.0, 300.0, 300.0, 20.0, 20.0, 20.0};
    std::vector<double> default_damping = {20.0, 20.0, 20.0, 3.0, 3.0, 3.0};
    std::vector<double> default_inertia = {8.0, 8.0, 8.0, 0.5, 0.5, 0.5};

    constant_params_.stiffness = loadVector6d(node, prefix + ".stiffness_tcp", default_stiffness);
    constant_params_.damping = loadVector6d(node, prefix + ".damping_tcp", default_damping);
    constant_params_.inertia = loadVector6d(node, prefix + ".inertia_tcp", default_inertia);

    Impedance<N>::K_ = constant_params_.stiffness;
    Impedance<N>::D_ = constant_params_.damping;
    Impedance<N>::H_ = constant_params_.inertia;
  }

  /**
 * @brief 加载 高恒定阻抗参数
 */
  void loadHighConstantParams(rclcpp::Node* node, const std::string& prefix)
  {
    std::vector<double> default_stiffness = {800.0, 800.0, 800.0, 40.0, 40.0, 40.0};
    std::vector<double> default_damping = {50.0, 50.0, 50.0, 8.0, 8.0, 8.0};
    std::vector<double> default_inertia = {8.0, 8.0, 8.0, 0.3, 0.3, 0.3};

    high_constant_params_.stiffness = loadVector6d(node, prefix + ".stiffness_tcp", default_stiffness);
    high_constant_params_.damping = loadVector6d(node, prefix + ".damping_tcp", default_damping);
    high_constant_params_.inertia = loadVector6d(node, prefix + ".inertia_tcp", default_inertia);
  }

  /**
* @brief 加载零刚度恒定阻抗参数
*/
  void loadFreeDragParams(rclcpp::Node* node, const std::string& prefix)
  {
    std::vector<double> default_stiffness = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::vector<double> default_damping = {1.0, 1.0, 1.0, 0.5, 0.5, 0.5};
    std::vector<double> default_inertia = {8.0, 8.0, 8.0, 0.5, 0.5, 0.5};

    free_drag_params_.stiffness = loadVector6d(node, prefix + ".stiffness_tcp", default_stiffness);
    free_drag_params_.damping = loadVector6d(node, prefix + ".damping_tcp", default_damping);
    free_drag_params_.inertia = loadVector6d(node, prefix + ".inertia_tcp", default_inertia);

  }

  /**
* @brief 加载tele恒定阻抗参数
*/
  void loadTeleLeaderParams(rclcpp::Node* node, const std::string& prefix)
  {
    std::vector<double> default_stiffness = {300.0, 300.0, 300.0, 20.0, 20.0, 20.0};
    std::vector<double> default_damping = {20.0, 20.0, 20.0, 3.0, 3.0, 3.0};
    std::vector<double> default_inertia = {8.0, 8.0, 8.0, 0.5, 0.5, 0.5};

    tele_leader_params_.stiffness = loadVector6d(node, prefix + ".stiffness_tcp", default_stiffness);
    tele_leader_params_.damping = loadVector6d(node, prefix + ".damping_tcp", default_damping);
    tele_leader_params_.inertia = loadVector6d(node, prefix + ".inertia_tcp", default_inertia);
  }

  /**
* @brief 加载tele恒定阻抗参数
*/
  void loadTeleFollowerParams(rclcpp::Node* node, const std::string& prefix)
  {

    std::vector<double> default_stiffness = {300.0, 300.0, 300.0, 20.0, 20.0, 20.0};
    std::vector<double> default_damping = {20.0, 20.0, 20.0, 3.0, 3.0, 3.0};
    std::vector<double> default_inertia = {8.0, 8.0, 8.0, 0.5, 0.5, 0.5};

    tele_follower_params_.stiffness = loadVector6d(node, prefix + ".stiffness_tcp", default_stiffness);
    tele_follower_params_.damping = loadVector6d(node, prefix + ".damping_tcp", default_damping);
    tele_follower_params_.inertia = loadVector6d(node, prefix + ".inertia_tcp", default_inertia);
  }

/**
 * @brief 加载自适应阻抗参数
 */
void loadAdaptiveParams(rclcpp::Node* node, const std::string& prefix)
{
  // ============ Stiffness 参数 ============

  ap_.Kp_e0 = loadCartesianDouble(
      node, prefix + ".Kp_e0", {200, 20});

    // if (!node->has_parameter(prefix + ".ei_K")) {
    //   throw std::runtime_error("Required parameter '" + prefix + ".ei_K' not found in config");
    // }
  ap_.ei_K = loadCartesianVectorDouble(
      node, prefix + ".ei_K",
      {0.02, 0.02, 0.03, 0.04, 0.05, 0.06},  // default trans
      {0.05, 0.07, 0.09, 0.011, 0.013, 0.015}); // default rot

  ap_.Kp_min_tsk = loadCartesianDouble(
      node, prefix + ".Kp_min_tsk", {200.0, 20.0});

  ap_.tau_err_rbt = loadVector<7>(
      node, prefix + ".tau_err_rbt", {1, 1, 0.5, 0.5, 0.2, 0.2, 0.2});


  Eigen::Matrix<double, 6, 1> F_max_tsk_temp;
  F_max_tsk_temp = loadVector6d(
      node, prefix + ".F_max_tsk",
      {50.0, 50.0, 50.0, 5.0, 5.0, 5.0});
    ap_.F_max_tsk.trans = F_max_tsk_temp.head(3);
    ap_.F_max_tsk.rot = F_max_tsk_temp.tail(3);

  // 对角矩阵：只需 7 个值
  ap_.Kp_max_joint = loadDiagonalMatrix7x7(
      node, prefix + ".Kp_max_joint",
      {500.0, 500.0, 400.0, 300.0, 400.0, 200.0, 200.0});

  ap_.a_f = loadCartesianDouble(
      node, prefix + ".a_f", {0.02, 0.02});

  ap_.a_s = loadCartesianDouble(
      node, prefix + ".a_s", {0.005, 0.005});

  // ============ Inertia 参数 ============

  ap_.H_des = loadCartesianDouble(
      node, prefix + ".H_des", {3.0, 0.3});

  ap_.H.topLeftCorner(3,3) = ap_.H_des.trans * Eigen::Matrix3d::Identity() * 2.0;
  ap_.H.bottomRightCorner(3,3) = ap_.H_des.rot * Eigen::Matrix3d::Identity() * 2.0;

  target_H66_ = ap_.H;

  ap_.dxi_H = loadCartesianVectorDouble(
      node, prefix + ".dxi_H",
      {0.1, 0.3},  // default trans
      {0.3, 1.0}); // default rot

  ap_.F_scale = loadCartesianDouble(
    node, prefix + ".F_scale", {25, 2.5});

  ap_.alpha = loadDouble(
      node, prefix + ".alpha", 0.3);

  ap_.beta = loadDouble(
      node, prefix + ".beta", 3.0);

  ap_.Kf_rbt_max.trans = 1 / ap_.alpha;
  ap_.Kf_rbt_max.rot = 1 / ap_.alpha;

  // ============ Damping 参数 ============

  // 对角矩阵：只需 7 个值
  ap_.Kv_max_joint = loadDiagonalMatrix7x7(
      node, prefix + ".Kv_max_joint",
      {100.0, 100.0, 80.0, 60.0, 40.0, 20.0, 20.0});

  ap_.D_max_joint = loadDiagonalMatrix7x7(
      node, prefix + ".D_max_joint",
      {100.0, 100.0, 80.0, 60.0, 40.0, 20.0, 20.0});


    // init

    ap_.F_com.trans = 0.0;
    ap_.F_com.rot = 0.0;

    ap_.e.trans << 0.0001 ,0 ,0;
    ap_.e.rot << 0.001 ,0 ,0;
    ap_.e_norm.trans = ap_.e.trans.norm();
    ap_.e_norm.rot = ap_.e.rot.norm();


  //   // ============ 打印所有加载的参数 ============
  // RCLCPP_INFO(node->get_logger(), "========== Adaptive Params Loaded ==========");
  //
  // RCLCPP_INFO(node->get_logger(), "Kp_e0: trans=%.2f, rot=%.2f",
  //             ap_.Kp_e0.trans, ap_.Kp_e0.rot);
  //
  // RCLCPP_INFO(node->get_logger(), "ei_K.trans: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
  //             ap_.ei_K.trans[0], ap_.ei_K.trans[1], ap_.ei_K.trans[2],
  //             ap_.ei_K.trans[3], ap_.ei_K.trans[4], ap_.ei_K.trans[5]);
  // RCLCPP_INFO(node->get_logger(), "ei_K.rot: [%.4f, %.4f, %.4f, %.4f, %.4f, %.4f]",
  //             ap_.ei_K.rot[0], ap_.ei_K.rot[1], ap_.ei_K.rot[2],
  //             ap_.ei_K.rot[3], ap_.ei_K.rot[4], ap_.ei_K.rot[5]);
  //
  // RCLCPP_INFO(node->get_logger(), "Kp_min_tsk: trans=%.2f, rot=%.2f",
  //             ap_.Kp_min_tsk.trans, ap_.Kp_min_tsk.rot);
  //
  // RCLCPP_INFO(node->get_logger(), "tau_err_rbt: [%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f]",
  //             ap_.tau_err_rbt(0), ap_.tau_err_rbt(1), ap_.tau_err_rbt(2),
  //             ap_.tau_err_rbt(3), ap_.tau_err_rbt(4), ap_.tau_err_rbt(5), ap_.tau_err_rbt(6));
  //
  // RCLCPP_INFO(node->get_logger(), "F_max_tsk.trans: [%.2f, %.2f, %.2f]",
  //             ap_.F_max_tsk.trans(0), ap_.F_max_tsk.trans(1), ap_.F_max_tsk.trans(2));
  // RCLCPP_INFO(node->get_logger(), "F_max_tsk.rot: [%.2f, %.2f, %.2f]",
  //             ap_.F_max_tsk.rot(0), ap_.F_max_tsk.rot(1), ap_.F_max_tsk.rot(2));
  //
  // RCLCPP_INFO(node->get_logger(), "Kp_max_joint diag: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
  //             ap_.Kp_max_joint(0,0), ap_.Kp_max_joint(1,1), ap_.Kp_max_joint(2,2),
  //             ap_.Kp_max_joint(3,3), ap_.Kp_max_joint(4,4), ap_.Kp_max_joint(5,5), ap_.Kp_max_joint(6,6));
  //
  // RCLCPP_INFO(node->get_logger(), "a_f: trans=%.4f, rot=%.4f", ap_.a_f.trans, ap_.a_f.rot);
  // RCLCPP_INFO(node->get_logger(), "a_s: trans=%.4f, rot=%.4f", ap_.a_s.trans, ap_.a_s.rot);
  //
  // RCLCPP_INFO(node->get_logger(), "H_des: trans=%.2f, rot=%.2f", ap_.H_des.trans, ap_.H_des.rot);
  //
  // RCLCPP_INFO(node->get_logger(), "dxi_H.trans: [%.2f, %.2f]", ap_.dxi_H.trans[0], ap_.dxi_H.trans[1]);
  // RCLCPP_INFO(node->get_logger(), "dxi_H.rot: [%.2f, %.2f]", ap_.dxi_H.rot[0], ap_.dxi_H.rot[1]);
  //
  // RCLCPP_INFO(node->get_logger(), "F_scale: trans=%.2f, rot=%.2f", ap_.F_scale.trans, ap_.F_scale.rot);
  // RCLCPP_INFO(node->get_logger(), "alpha=%.4f, beta=%.4f", ap_.alpha, ap_.beta);
  // RCLCPP_INFO(node->get_logger(), "Kf_rbt_max: trans=%.4f, rot=%.4f", ap_.Kf_rbt_max.trans, ap_.Kf_rbt_max.rot);
  //
  // RCLCPP_INFO(node->get_logger(), "Kv_max_joint diag: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
  //             ap_.Kv_max_joint(0,0), ap_.Kv_max_joint(1,1), ap_.Kv_max_joint(2,2),
  //             ap_.Kv_max_joint(3,3), ap_.Kv_max_joint(4,4), ap_.Kv_max_joint(5,5), ap_.Kv_max_joint(6,6));
  //
  // RCLCPP_INFO(node->get_logger(), "D_max_joint diag: [%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f]",
  //             ap_.D_max_joint(0,0), ap_.D_max_joint(1,1), ap_.D_max_joint(2,2),
  //             ap_.D_max_joint(3,3), ap_.D_max_joint(4,4), ap_.D_max_joint(5,5), ap_.D_max_joint(6,6));
  //
  // RCLCPP_INFO(node->get_logger(), "================================================");
}

  // void loadAdaptiveParams(rclcpp::Node* node, const std::string& prefix)
  // {
  //   std::vector<double> default_stiffness = {300.0, 300.0, 300.0, 20.0, 20.0, 20.0};
  //   std::vector<double> default_damping = {20.0, 20.0, 20.0, 3.0, 3.0, 3.0};
  //   std::vector<double> default_inertia = {8.0, 8.0, 8.0, 0.5, 0.5, 0.5};
  //   std::vector<double> default_stiffness_min = {50.0, 50.0, 50.0, 5.0, 5.0, 5.0};
  //   std::vector<double> default_stiffness_max = {800.0, 800.0, 800.0, 40.0, 40.0, 40.0};
  //   std::vector<double> default_damping_min = {5.0, 5.0, 5.0, 1.0, 1.0, 1.0};
  //   std::vector<double> default_damping_max = {50.0, 50.0, 50.0, 8.0, 8.0, 8.0};
  //   std::vector<double> default_inertia_min = {8.0, 8.0, 8.0, 0.5, 0.5, 0.5};
  //   std::vector<double> default_inertia_max = {20.0, 20.0, 20.0, 2.0, 2.0, 2.0};
  //   std::vector<double> default_gain_stiffness = {10.0, 10.0, 10.0, 2.0, 2.0, 2.0};
  //   std::vector<double> default_gain_damping = {5.0, 5.0, 5.0, 1.0, 1.0, 1.0};
  //   std::vector<double> default_error_threshold = {0.01, 0.01, 0.01, 0.05, 0.05, 0.05};
  //
  //   ap_.stiffness_init = loadVector6d(node, prefix + ".stiffness_tcp_init", default_stiffness);
  //   ap_.damping_init = loadVector6d(node, prefix + ".damping_tcp_init", default_damping);
  //   ap_.inertia = loadVector6d(node, prefix + ".inertia_tcp", default_inertia);
  //   ap_.stiffness_min = loadVector6d(node, prefix + ".stiffness_min", default_stiffness_min);
  //   ap_.stiffness_max = loadVector6d(node, prefix + ".stiffness_max", default_stiffness_max);
  //   ap_.damping_min = loadVector6d(node, prefix + ".damping_min", default_damping_min);
  //   ap_.damping_max = loadVector6d(node, prefix + ".damping_max", default_damping_max);
  //   ap_.inertia_min = loadVector6d(node, prefix + ".inertia_min", default_inertia_min);
  //   ap_.inertia_max = loadVector6d(node, prefix + ".inertia_max", default_inertia_max);
  //   ap_.adaptation_gain_stiffness = loadVector6d(node, prefix + ".adaptation_gain_stiffness", default_gain_stiffness);
  //   ap_.adaptation_gain_damping = loadVector6d(node, prefix + ".adaptation_gain_damping", default_gain_damping);
  //   ap_.error_threshold = loadVector6d(node, prefix + ".error_threshold", default_error_threshold);
  // }

  /**
   * @brief 加载安全限制参数
   */
  void loadSafetyParams(rclcpp::Node* node, const std::string& prefix)
  {
    std::vector<double> default_max_force = {80.0, 80.0, 80.0, 10.0, 10.0, 10.0};
    std::vector<double> default_max_pos_error = {0.2, 0.2, 0.2, 0.8, 0.8, 0.8};
    std::vector<double> default_collision_threshold = {60.0, 60.0, 60.0, 8.0, 8.0, 8.0};
    std::vector<double> default_stiffness_min = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::vector<double> default_stiffness_max = {1000.0, 1000.0, 1000.0, 50.0, 50.0, 50.0};
    std::vector<double> default_damping_min = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::vector<double> default_damping_max = {150.0, 150.0, 150.0, 20.0, 20.0, 20.0};
    std::vector<double> default_inertia_min = {2.0, 2.0, 2.0, 0.05, 0.05, 0.05};
    std::vector<double> default_inertia_max = {20.0, 20.0, 20.0, 2.0, 2.0, 2.0};
    std::vector<double> default_stiffness_rate = {1000.0, 1000.0, 1000.0, 100.0, 100.0, 100.0};
    std::vector<double> default_damping_rate = {100.0, 100.0, 100.0, 10.0, 10.0, 10.0};
    std::vector<double> default_inertia_rate = {50.0, 50.0, 50.0, 10.0, 10.0, 10.0};

    safety_limits_.max_force = loadVector6d(node, prefix + ".max_force", default_max_force);
    safety_limits_.max_position_error = loadVector6d(node, prefix + ".max_position_error", default_max_pos_error);
    safety_limits_.collision_threshold = loadVector6d(node, prefix + ".collision_threshold", default_collision_threshold);
    safety_limits_.stiffness_min = loadVector6d(node, prefix + ".stiffness_min", default_stiffness_min);
    safety_limits_.stiffness_max = loadVector6d(node, prefix + ".stiffness_max", default_stiffness_max);
    safety_limits_.damping_min = loadVector6d(node, prefix + ".damping_min", default_damping_min);
    safety_limits_.damping_max = loadVector6d(node, prefix + ".damping_max", default_damping_max);
    safety_limits_.inertia_min = loadVector6d(node, prefix + ".inertia_min", default_inertia_min);
    safety_limits_.inertia_max = loadVector6d(node, prefix + ".inertia_max", default_inertia_max);
    safety_limits_.stiffness_rate_limit = loadVector6d(node, prefix + ".stiffness_rate_limit", default_stiffness_rate);
    safety_limits_.damping_rate_limit = loadVector6d(node, prefix + ".damping_rate_limit", default_damping_rate);
    safety_limits_.inertia_rate_limit = loadVector6d(node, prefix + ".inertia_rate_limit", default_inertia_rate);
  }

  /**
 * @brief 获取当前算法名称字符串
 */
  std::string getCurrentAlgorithmName() const
  {
    return algorithmToString(current_algorithm_);
  }

  /**
   * @brief 初始化为恒定阻抗模式
   */
  void initializeAsConstant()
  {
    current_algorithm_ = ImpedanceAlgorithm::CONSTANT;

    Impedance<N>::K_ = constant_params_.stiffness;
    Impedance<N>::D_ = constant_params_.damping;
    Impedance<N>::H_ = constant_params_.inertia;

    target_K_ = constant_params_.stiffness;
    target_D_ = constant_params_.damping;
    target_H_ = constant_params_.inertia;

    prev_K_ = Impedance<N>::K_;
    prev_D_ = Impedance<N>::D_;
    prev_H_ = Impedance<N>::H_;
  }

  /**
   * @brief 计算恒定阻抗（直接使用配置值）
   */
  void computeConstantImpedance()
  {
    target_K_ = constant_params_.stiffness;
    target_D_ = constant_params_.damping;
    target_H_ = constant_params_.inertia;
  }

  /**
 * @brief 计算恒定阻抗（直接使用配置值）
 */
  void computeHighConstantImpedance()
  {
    target_K_ = high_constant_params_.stiffness;
    target_D_ = high_constant_params_.damping;
    target_H_ = high_constant_params_.inertia;
  }

  /**
* @brief 计算恒定阻抗（直接使用配置值）
*/
  void computeFreeFragImpedance()
  {
    target_K_ = free_drag_params_.stiffness;
    target_D_ = free_drag_params_.damping;
    target_H_ = free_drag_params_.inertia;
  }

  /**
* @brief 计算恒定阻抗（直接使用配置值）
*/
  void computeTeleLeaderImpedance()
  {
    target_K_ = tele_leader_params_.stiffness;
    target_D_ = tele_leader_params_.damping;
    target_H_ = tele_leader_params_.inertia;
  }

  /**
* @brief 计算恒定阻抗（直接使用配置值）
*/
  void computeTeleFollowerImpedance()
  {
    target_K_ = tele_follower_params_.stiffness;
    target_D_ = tele_follower_params_.damping;
    target_H_ = tele_follower_params_.inertia;
  }

  /**
 * @brief 计算自适应阻抗
 * 基于位置误差动态调整刚度, 阻尼, inertia
 **/
  // 假设 T 是 RobotState
  void computeAdaptiveImpedance(
      State_Cartesian* desiredState_,
      State_Cartesian* actualState_,
      Eigen::Matrix<double, N, N> M_,
      Eigen::Matrix<double, N, 7> J_)
  {

    static_assert(N == 6, "estimateActAcc only supports N=6");

    // 打印 CartesianImpedanceData<double>
    auto printCartesian = [](const std::string& name, const CartesianImpedanceData<double>& data) {
      std::cout << name << ": trans=" << data.trans << ", rot=" << data.rot << std::endl;
    };

    // 打印 CartesianImpedanceData<std::vector<double>>
    auto printCartesianVec = [](const std::string& name, const CartesianImpedanceData<std::vector<double>>& data) {
      std::cout << name << " trans: [";
      for (size_t i = 0; i < data.trans.size(); ++i) {
        std::cout << data.trans[i] << (i < data.trans.size()-1 ? ", " : "");
      }
      std::cout << "], rot: [";
      for (size_t i = 0; i < data.rot.size(); ++i) {
        std::cout << data.rot[i] << (i < data.rot.size()-1 ? ", " : "");
      }
      std::cout << "]" << std::endl;
    };

    // Eigen 类型的 CartesianImpedanceData
    auto printCartesianEigen = [](const std::string& name, const auto& data) {
      std::cout << "  " << name << ":\n"
                << "    trans: " << data.trans.transpose() << "\n"
                << "    rot:   " << data.rot.transpose() << "\n";
    };

    // 打印 Eigen 矩阵/向量
    auto printMat = [](const std::string& name, const auto& mat) {
      std::cout << "  " << name << ":\n" << mat << "\n";
    };

    auto printVal = [](const std::string& name, const auto& val) {
      std::cout << "  " << name << ": " << val << "\n";
    };


    // // 使用
    // std::cout << "=== Adaptive Parameters ===" << std::endl;
    //
    // // Stiffness
    // printCartesian("Kp_e0", ap_.Kp_e0);
    // printCartesianVec("ei_K", ap_.ei_K);
    // printCartesian("Kp_min_tsk", ap_.Kp_min_tsk);
    // printEigen("tau_err_rbt", ap_.tau_err_rbt);
    // printEigen("F_max_tsk", ap_.F_max_tsk);
    // std::cout << "Kp_max_joint:\n" << ap_.Kp_max_joint << std::endl;
    //
    // printCartesian("a_f", ap_.a_f);
    // printCartesian("a_s", ap_.a_s);
    // printCartesian("a", ap_.a);
    //
    // // Inertia
    // printCartesian("H_des", ap_.H_des);
    // printCartesian("Kf_rbt_max", ap_.Kf_rbt_max);
    // printCartesianVec("dxi_H", ap_.dxi_H);
    // printCartesian("F_scale", ap_.F_scale);
    // std::cout << "alpha: " << ap_.alpha << ", beta: " << ap_.beta << std::endl;

    ::Pose desired_position, actual_position;
    desired_position = desiredState_->position;
    actual_position = actualState_->position;

    auto position_error_Cart = actual_position - desired_position;
    auto velocity_error_Cart = actualState_->vel - desiredState_->vel;

    ap_.e.trans = position_error_Cart.head(3);
    ap_.e.rot = position_error_Cart.tail(3);
    ap_.e_norm.trans = ap_.e.trans.norm();
    ap_.e_norm.rot = ap_.e.rot.norm();

    if (ap_.e_norm.trans < 1e-6) {
      ap_.e.trans = Eigen::Vector3d::UnitX() * 1e-6;
      ap_.e_norm.trans = 1e-6;
    }

    if (ap_.e_norm.rot < 1e-6) {
      ap_.e.rot = Eigen::Vector3d::UnitX() * 1e-6;
      ap_.e_norm.rot = 1e-6;
    }

    ap_.de.trans = velocity_error_Cart.head(3);
    ap_.de.rot = velocity_error_Cart.tail(3);
    ap_.de_norm.trans = ap_.de.trans.norm();
    ap_.de_norm.rot = ap_.de.rot.norm();

    ap_.dx.trans = actualState_->vel.head(3);
    ap_.dx.rot = actualState_->vel.tail(3);
    ap_.dx_norm.trans = ap_.dx.trans.norm();
    ap_.dx_norm.rot = ap_.dx.rot.norm();

    ap_.Fext.trans = actualState_->force.head(3);
    ap_.Fext.rot = actualState_->force.tail(3);
    ap_.Fext_norm.trans = ap_.Fext.trans.norm();
    ap_.Fext_norm.rot = ap_.Fext.rot.norm();

    // robot
    ap_.M.trans = M_.topLeftCorner(3,3);
    ap_.M.rot = M_.bottomRightCorner(3,3);
    ap_.J.trans = J_.topRows(3);
    ap_.J.rot = J_.bottomRows(3);

    ap_.J_pinv.trans = ap_.J.trans.completeOrthogonalDecomposition().pseudoInverse();
    ap_.J_pinv.rot = ap_.J.rot.completeOrthogonalDecomposition().pseudoInverse();

    // ap_.Kp_max_Cart = (J_ * ap_.Kp_max_joint.inverse()
    //   * J_.transpose() * M_ * ap_.H).inverse();

    // ap_.Kp_max_Cart = (J_ * ap_.Kp_max_joint.inverse() * J_.transpose()* M_ * ap_.H.inverse()).inverse();
    //
    // ap_.D_max_Cart = (J_ * ap_.D_max_joint.inverse() * J_.transpose() * M_ * ap_.H.inverse()).inverse();

    ap_.Kp_max_Cart = (J_ * ap_.Kp_max_joint.inverse() * J_.transpose()).inverse();

    ap_.D_max_Cart = (J_ * ap_.D_max_joint.inverse() * J_.transpose()).inverse();


    // std::cout << "\n============================== DEBUG START ==============================\n";
    //
    // printCartesianEigen("ap_.e", ap_.e);
    // printCartesianEigen("ap_.de", ap_.de);
    // printCartesianEigen("ap_.dx", ap_.dx);
    // printCartesianEigen("ap_.Fext", ap_.Fext);
    //
    // printCartesian("ap_.e_norm", ap_.e_norm);
    // printCartesian("ap_.de_norm", ap_.de_norm);
    // printCartesian("ap_.dx_norm", ap_.dx_norm);
    // printCartesian("ap_.Fext_norm", ap_.Fext_norm);
    //
    // printCartesianVec("ap_.ei_K", ap_.ei_K);
    // printCartesianVec("ap_.dxi_H", ap_.dxi_H);
    //
    // printMat("M_", M_);
    // printMat("J_", J_);
    //
    //
    // printMat("J_ * ap_.Kp_max_joint.inverse() * J_.transpose()", J_ * ap_.Kp_max_joint.inverse() * J_.transpose());
    // printMat("M_ * ap_.H.inverse()", M_ * ap_.H.inverse());
    // printMat("ap_.Kp_max_Cart", ap_.Kp_max_Cart);
    // printMat("ap_.D_max_Cart", ap_.D_max_Cart);


    double sigmoid_value_copy;
    for (size_t se = 0; se < 2; ++se) {
      std::string tag = (se == 0) ? "[trans]" : "[rot]";

      // stiffness
      double Kp_min_rbt = std::abs((ap_.e[se].transpose() * (ap_.J_pinv[se].transpose() *
                         ap_.tau_err_rbt).asDiagonal() * ap_.e[se] / ap_.e_norm[se]
                         / ap_.e_norm[se] / ap_.ei_K[se][0]).value());

      ap_.Kp_min_ctrl[se] = std::max(ap_.Kp_min_tsk[se], Kp_min_rbt);

      double Kp_max_tsk = std::abs(ap_.e[se].transpose() * ap_.F_max_tsk[se].asDiagonal() * ap_.e[se])
                          / ap_.e_norm[se] / ap_.e_norm[se] / ap_.e_norm[se];
      
      Eigen::Matrix<double, 6, 1> e6d = Eigen::Matrix<double, 6, 1>::Zero();
      e6d.segment<3>(se * 3) = ap_.e[se];

      double Kp_max_rbt = (e6d.transpose() * ap_.Kp_max_Cart * e6d / e6d.norm()/ e6d.norm()).value();

      ap_.Kp_max_ctrl[se] = std::min(Kp_max_tsk, Kp_max_rbt);

      ap_.a[se] = ap_.a_s[se];

      ap_.F_flt[se] = ap_.a[se] * std::abs((ap_.e[se].transpose() * ap_.Fext[se].asDiagonal() * ap_.e[se] / ap_.e_norm[se] / ap_.e_norm[se]).value())
      + (1 - ap_.a[se]) * ap_.F_flt[se];

      ExponentialSpline spline(ap_.ei_K[se], ap_.Kp_min_ctrl[se]);

      ap_.Kp[se] = spline.eval_y(ap_.e_norm[se]);

      ap_.Kp[se] = std::clamp(ap_.Kp[se], ap_.Kp_min_ctrl[se], ap_.Kp_max_ctrl[se]);

      ap_.F_com_max[se] = (ap_.Kp[se] - ap_.Kp_min_ctrl[se]) * ap_.e_norm[se];

      ap_.F_com[se] = std::clamp(ap_.F_flt[se], 0.0, ap_.F_com_max[se]);

      ap_.delta_Kp[se] = - ap_.F_com[se] / ap_.e_norm[se];

      ap_.Kp[se] = ap_.Kp[se] + ap_.delta_Kp[se];

      // std::cout << "\n--- " << tag << " Adaptive Stiffness ---\n"
      //           << tag << " Kp_min_rbt: " << Kp_min_rbt << "\n"
      //           << tag << " Kp_min_tsk: " << ap_.Kp_min_tsk[se] << "\n"
      //           << tag << " Kp_min_ctrl: " << ap_.Kp_min_ctrl[se] << "\n"
      //           << tag << " std::abs(ap_.e[se].transpose() * ap_.F_max_tsk[se]): " << std::abs(ap_.e[se].transpose() * ap_.F_max_tsk[se]) << "\n"
      //           << tag << " Kp_max_tsk: " << Kp_max_tsk << "\n"
      //           << tag << " Kp_max_rbt: " << Kp_max_rbt << "\n"
      //           << tag << " Kp_max_ctrl: " << ap_.Kp_max_ctrl[se] << "\n"
      //           << tag << " a: " << ap_.a[se] << "\n"
      //           << tag << " F_flt: " << ap_.F_flt[se] << "\n"
      //           << tag << " Kp (before delta): " << (ap_.Kp[se] - ap_.delta_Kp[se]) << "\n"
      //           << tag << " F_com_max: " << ap_.F_com_max[se] << "\n"
      //           << tag << " F_com: " << ap_.F_com[se] << "\n"
      //           << tag << " delta_Kp: " << ap_.delta_Kp[se] << "\n"
      //           << tag << " Kp (final): " << ap_.Kp[se] << "\n"
      //           << tag << " delta_e0_K: " << ap_.delta_e0_K[se] << std::endl;

      ap_.delta_e0_K[se] = std::max(0.0, ap_.e_norm[se] - spline.inverse(ap_.Kp[se]));

      ap_.Kp[se] = std::clamp(ap_.Kp[se], ap_.Kp_min_ctrl[se], ap_.Kp_max_ctrl[se]);


      // inertia
      // ap_.F_acc_hat[se] = - ap_.Kp[se] * ap_.e[se] - ap_.Kv[se] * ap_.de[se]
      // - ap_.D[se] * ap_.dx[se] + ap_.Fext[se] - ap_.F_com[se]*ap_.e[se]/ap_.e_norm[se];

      ap_.F_acc_hat[se] = - ap_.Kp[se] * ap_.e[se] - ap_.Kv[se] * ap_.de[se]
      - ap_.D[se] * ap_.dx[se] + ap_.Fext[se];

      Eigen::Matrix<double, 6, 1> F_acc_6d = Eigen::Matrix<double, 6, 1>::Zero();
      F_acc_6d.segment<3>(se * 3) = ap_.F_acc_hat[se];

      ap_.M_n[se] = (F_acc_6d.transpose() * M_ * F_acc_6d).value() / F_acc_6d.norm() / F_acc_6d.norm();

      ap_.Kf_max_ctrl[se] = std::clamp(ap_.M_n[se] / ap_.H_des[se], 1.0, ap_.Kf_rbt_max[se]);

      if (ap_.dx_norm[se] < ap_.dxi_H[se][0]) {
        ap_.Kf[se] = ap_.Kf_max_ctrl[se];
      }else if (ap_.dx_norm[se] > ap_.dxi_H[se][1]) {
        ap_.Kf[se] = 1.0;
      }else {
        ap_.Kf[se] = ap_.Kf_max_ctrl[se] - (ap_.Kf_max_ctrl[se] - 1.0)
        * (ap_.dx_norm[se] - ap_.dxi_H[se][0]) / (ap_.dxi_H[se][1] - ap_.dxi_H[se][0]);
      }

      ap_.delta_Kf[se] = std::clamp(-ap_.F_com[se] / ap_.F_scale[se],
                                    1.0 - ap_.Kf[se], 0.0);

      ap_.Kf[se] = ap_.Kf[se] + ap_.delta_Kf[se];

      ap_.H_n[se] = ap_.M_n[se] / ap_.Kf[se];

      // std::cout << "\n--- " << tag << " Inertia Shaping ---\n"
      // << tag << " F_acc_hat: " << ap_.F_acc_hat[se].transpose() << "\n"
      //           << tag << " F_acc_6d: " << F_acc_6d.transpose() << "\n"
      //           << tag << " F_acc_6d.norm: " << F_acc_6d.norm() << "\n"
      //           << tag << " M_n: " << ap_.M_n[se] << "\n"
      //           << tag << " H_des: " << ap_.H_des[se] << "\n"
      //           << tag << " Kf_rbt_max: " << ap_.Kf_rbt_max[se] << "\n"
      //           << tag << " Kf_max_ctrl: " << ap_.Kf_max_ctrl[se] << "\n"
      //           << tag << " dx_norm: " << ap_.dx_norm[se] << "\n"
      //           << tag << " dxi_H: [" << ap_.dxi_H[se][0] << ", " << ap_.dxi_H[se][1] << "]\n"
      // << tag << " Kf (before delta): " << (ap_.Kf[se] - ap_.delta_Kf[se]) << "\n"
      //           << tag << " F_scale: " << ap_.F_scale[se] << "\n"
      // << tag << " delta_Kf: " << ap_.delta_Kf[se] << "\n"
      // << tag << " Kf (final): " << ap_.Kf[se] << "\n"
      // << tag << " H_n: " << ap_.H_n[se]
      // << std::endl;


      // damping
      Eigen::Matrix<double, 6, 1> dx6d = Eigen::Matrix<double, 6, 1>::Zero();
      dx6d.segment<3>(se * 3) = ap_.dx[se];

      double D_max = (dx6d.transpose() * ap_.D_max_Cart * dx6d / dx6d.norm()/ dx6d.norm()).value();

      ap_.D_com[se] = 0;

      // !!!!!!!!!!!
      double D_Kv = 2  * std::sqrt(ap_.H_n[se] * ap_.Kp[se]);
      D_Kv = std::clamp(D_Kv, 0.0, D_max);
      ap_.D[se] = D_Kv / (ap_.Kf[se] + 1.0);
      ap_.Kv[se] = D_Kv * ap_.Kf[se] / (ap_.Kf[se] + 1.0);

        // std::cout << "\n--- " << tag << " Damping ---\n"
        //     << tag << " dx6d: " << dx6d.transpose() << "\n"
        //     << tag << " dx6d.norm: " << dx6d.norm() << "\n"
        //     << tag << " D_max: " << D_max << "\n"
        //     << tag << " D_com: " << ap_.D_com[se] << "\n"
        //     << tag << " H_n: " << ap_.H_n[se] << "\n"
        //     << tag << " Kp: " << ap_.Kp[se] << "\n"
        //     << tag << " D_Kv (raw): " << 2 * std::sqrt(ap_.H_n[se] * ap_.Kp[se]) << "\n"
        //     << tag << " D_Kv (clamped): " << D_Kv << "\n"
        //     << tag << " Kf: " << ap_.Kf[se] << "\n"
        //     << tag << " D: " << ap_.D[se] << "\n"
        //     << tag << " Kv: " << ap_.Kv[se] << std::endl;

      }

      target_K_.head(3).fill(ap_.Kp.trans);
      target_K_.tail(3).fill(ap_.Kp.rot);
      target_D_.head(3).fill(ap_.D.trans);
      target_D_.tail(3).fill(ap_.D.rot);
      target_Kv_.head(3).fill(ap_.Kv.trans);
      target_Kv_.tail(3).fill(ap_.Kv.rot);
      target_H_.head(3).fill(ap_.H_n.trans);
      target_H_.tail(3).fill(ap_.H_n.rot);

      // limit rate
      for (size_t i = 0; i < N; ++i) {
        // 计算允许的最大变化量
        double max_delta_K = safety_limits_.stiffness_rate_limit[i] * ctrl_period_;
        double max_delta_D = safety_limits_.damping_rate_limit[i] * ctrl_period_;
        double max_delta_H = safety_limits_.inertia_rate_limit[i] * ctrl_period_;

        // 限制刚度变化率
        double delta_K = target_K_[i] - prev_K_[i];
        delta_K = std::clamp(delta_K, -max_delta_K, max_delta_K);
        Impedance<N>::K_[i] = prev_K_[i] + delta_K;

        // 限制阻尼变化率
        double delta_D = target_D_[i] - prev_D_[i];
        delta_D = std::clamp(delta_D, -max_delta_D, max_delta_D);
        Impedance<N>::D_[i] = prev_D_[i] + delta_D;

        // 限制阻尼变化率
        double delta_Kv = target_Kv_[i] - prev_Kv_[i];
        delta_Kv = std::clamp(delta_Kv, -max_delta_D, max_delta_D);
        Kv_[i] = prev_Kv_[i] + delta_Kv;

        // 限制惯性变化率
        double delta_H = target_H_[i] - prev_H_[i];
        delta_H = std::clamp(delta_H, -max_delta_H, max_delta_H);
        Impedance<N>::H_[i] = prev_H_[i] + delta_H;

      // inertia Matrix 66
      Eigen::Matrix<double, 6, 2> Q = Eigen::Matrix<double, 6, 2>::Zero();
      Q.topLeftCorner(3,1) = ap_.F_acc_hat.trans / ap_.F_acc_hat.trans.norm();
      Q.bottomRightCorner(3,1) = ap_.F_acc_hat.rot / ap_.F_acc_hat.rot.norm();

      Eigen::Matrix<double, 2, 1> H_n = Eigen::Matrix<double, 2, 1>::Zero();
      H_n(0) = target_H_[0];
      H_n(1) = target_H_[3];

      inertia::InertiaProjector projector;
      projector.enable_diagnostics(true);

      auto result = projector.project(M_, Q, H_n, ap_.alpha, ap_.beta,
                                      inertia::ProjectionMethod::DECOUPLE_ORIGINAL);

      ap_.H = result.X_final;

      target_H66_ = ap_.H;

      Eigen::Matrix<double, 6, 6> MH_inv = M_ * ap_.H.inverse();

      // 方法1：只要特征值
      Eigen::EigenSolver<Eigen::Matrix<double, 6, 6>> solver(MH_inv, false);
      Eigen::VectorXcd eigenvalues = solver.eigenvalues();  // 复数特征值

      // std::cout << "\n--- Inertia Matrix 6x6 ---\n"
      // << " F_acc_hat.trans: " << ap_.F_acc_hat.trans.transpose() << "\n"
      // << " F_acc_hat.trans.norm: " << ap_.F_acc_hat.trans.norm() << "\n"
      // << " F_acc_hat.rot: " << ap_.F_acc_hat.rot.transpose() << "\n"
      // << " F_acc_hat.rot.norm: " << ap_.F_acc_hat.rot.norm() << "\n"
      // << " Q:\n" << Q << "\n"
      // << " H_n: " << H_n.transpose() << "\n"
      // << " alpha: " << ap_.alpha << "\n"
      // << " beta: " << ap_.beta << "\n"
      // << " M_:\n" << M_ << "\n"
      // << " ap_.H (result):\n" << ap_.H << "\n"
      // << " M_ * ap_.H.inverse():\n" << M_ * ap_.H.inverse() << "\n"
      // << " eigenvalues:\n" << eigenvalues.transpose() << "\n"
      // << " sim_H:\n" << sim_H << "\n"
      // << " sim_H.inverse():\n" << sim_H.inverse() << "\n"
      // << " M_ * ap_.H.inverse():\n" << M_ * ap_.H.inverse() << "\n"
      // << " almp \n" << M_ * ap_.H.inverse() * sim_F_ctrl << "\n"
      // << " M_ * sim_H.inverse():\n" << M_ * sim_H.inverse() << "\n"
      // << " almp \n" << M_ * sim_H.inverse() * sim_F_ctrl << "\n"
      // << std::endl;
    }


    // Eigen::Matrix<double, 6, 1> sim_F_ctrl;
    // sim_F_ctrl.fill(10);
    // sim_F_ctrl.tail(3) * 0.1;
    // Eigen::Matrix<double, 6, 6> sim_H;
    // sim_H.setZero();
    // sim_H(0,0) = 3;
    // sim_H(1,1) = 3;
    // sim_H(2,2) = 3;
    // sim_H(3,3) = 0.3;
    // sim_H(4,4) = 0.3;
    // sim_H(5,5) = 0.3;



    // Eigen::Matrix<double, 6, 6> MH_inv = M_ * ap_.H.inverse();
    // Eigen::VectorXcd eigenvalues = MH_inv.eigenvalues();
    //
    // std::cout << " M_ * ap_.H.inverse():\n" << MH_inv << "\n"
    //           << " eigenvalues (real): " << eigenvalues.real().transpose() << "\n"
    //           << " eigenvalues (imag): " << eigenvalues.imag().transpose() << "\n";
    //
    // MH_inv = M_ * sim_H.inverse();
    // eigenvalues = MH_inv.eigenvalues();
    // std::cout << " M_ * sim_H.inverse():\n" << MH_inv << "\n"
    //       << " eigenvalues sim_H (real): " << eigenvalues.real().transpose() << "\n"
    //       << " eigenvalues sim_H (imag): " << eigenvalues.imag().transpose() << "\n";

  }



  double sigmoid(double x) {
    double z = std::exp(-x);
    return 1.0 / (1.0 + std::exp(-x));
  }

  /**
   * @brief 应用变化率限制，实现平滑过渡
   */
  void applyRateLimits()
  {
    for (size_t i = 0; i < N; ++i) {
      // 计算允许的最大变化量
      double max_delta_K = safety_limits_.stiffness_rate_limit[i] * ctrl_period_;
      double max_delta_D = safety_limits_.damping_rate_limit[i] * ctrl_period_;
      double max_delta_H = safety_limits_.inertia_rate_limit[i] * ctrl_period_;

      // 限制刚度变化率
      double delta_K = target_K_[i] - prev_K_[i];
      delta_K = std::clamp(delta_K, -max_delta_K, max_delta_K);
      Impedance<N>::K_[i] = prev_K_[i] + delta_K;

      // 限制阻尼变化率
      double delta_D = target_D_[i] - prev_D_[i];
      delta_D = std::clamp(delta_D, -max_delta_D, max_delta_D);
      Impedance<N>::D_[i] = prev_D_[i] + delta_D;

      // 限制惯性变化率
      double delta_H = target_H_[i] - prev_H_[i];
      delta_H = std::clamp(delta_H, -max_delta_H, max_delta_H);
      Impedance<N>::H_[i] = prev_H_[i] + delta_H;
    }
  }


  /**
   * @brief 应用全局安全限制
   */
  void applySafetyLimits()
  {
    for (size_t i = 0; i < N; ++i) {
      Impedance<N>::K_[i] = std::clamp(Impedance<N>::K_[i],
                                        safety_limits_.stiffness_min[i],
                                        safety_limits_.stiffness_max[i]);
      Impedance<N>::D_[i] = std::clamp(Impedance<N>::D_[i],
                                        safety_limits_.damping_min[i],
                                        safety_limits_.damping_max[i]);
      Impedance<N>::H_[i] = std::clamp(Impedance<N>::H_[i],
                                        safety_limits_.inertia_min[i],
                                        safety_limits_.inertia_max[i]);
    }
  }
};



// 类型别名
using VariableImpedanceCart = VariableImpedance<6>;

#endif //ROS2_WS_VARIABLE_IMP_H