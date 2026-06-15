// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <Eigen/Eigen>
#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
namespace minder1_franka_interface {

/**
 * Generic function to find an element in vector and also its position. It
 * returns a pair of bool & int. The function will return if the first match is
 * found.
 * @tparam T Type of the element in the vector.
 * @param vec_of_elements Vector to find the element from.
 * @param element The element to find.
 * @return A pair of <bool, int>. The bool represents if element is present in
 * vector or not. The int represents the index of element in vector if its found
 * else -1.
 */
template <typename T>
auto findInVector(const std::vector<T> &vec_of_elements, const T &element)
    -> std::pair<bool, int> {
  std::pair<bool, int> result;
  // Find given element in vector
  auto iterator =
      std::find(vec_of_elements.begin(), vec_of_elements.end(), element);
  if (iterator != vec_of_elements.end()) {
    result.second = distance(vec_of_elements.begin(), iterator);
    result.first = true;
  } else {
    result.first = false;
    result.second = -1;
  }
  return result;
}

template <typename T>
void logArrayLike(const rclcpp::Logger &logger, const T &array) {
  for (size_t i = 0; i < array.size(); ++i) {
    RCLCPP_INFO_STREAM(logger, "#" << i << ": " << array[i]);
  }
}

template <typename T>
void logArrayLike(const rclcpp::Logger &logger, const T &array,
                  const std::vector<int> &highlights) {
  for (size_t i = 0; i < array.size(); ++i) {
    if (const auto [fst, snd] = findInVector<int>(highlights, i); fst) {
      RCLCPP_WARN_STREAM(logger, "#" << i << ": " << array[i]);
    } else {
      RCLCPP_INFO_STREAM(logger, "#" << i << ": " << array[i]);
    }
  }
}

template <typename T>
auto allClose(const T &first, const T &second, std::vector<int> &violated_i,
              T &residual, const T &tol) -> bool {
  assert(first.size() == second.size() == tol.size() == residual.size());

  for (size_t i = 0; i < tol.size(); ++i) {
    if (tol[i] <= 0) {
      throw std::invalid_argument("Tolerance must be positive");
    }
  }

  for (size_t i = 0; i < first.size(); ++i) {
    auto error = fabs(first[i] - second[i]);
    residual[i] = error;
    if (error > tol[i]) {
      violated_i.push_back(i);
    }
  }
  return violated_i.empty();
}

template <typename T>
auto allClose(const T &first, const T &second, const double &tolerance)
    -> bool {
  assert(first.size() == second.size());
  if (tolerance <= 0) {
    throw std::invalid_argument("Tolerance must be positive");
  }

  for (size_t i = 0; i < first.size(); ++i) {
    if (fabs(first[i] - second[i]) > tolerance) {
      return false;
    }
  }
  return true;
}

template <typename T> std::string arrayLikeToString(const T &arr) {
  std::ostringstream oss;
  for (size_t i = 0; i < arr.size(); ++i) {
    oss << arr[i];
    if (i != arr.size() - 1) {
      oss << ","; // Add a comma if it's not the last element
    }
  }
  return oss.str();
}

inline auto getIndex(const std::vector<std::string> &names,
                     const std::string &target) -> int {
  if (const auto res = std::find(names.cbegin(), names.cend(), target);
      res != names.end()) {
    return res - names.begin();
  }
  return -1;
}

inline auto hasSubString(const std::string &main_str,
                         const std::string &sub_str) -> bool {
  if (const size_t pos = main_str.find(sub_str); pos != std::string::npos) {
    return true;
  }
  return false;
}

inline bool isLegalTransform(const Eigen::Matrix4d &matrix) {
  if ((matrix.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-6) {
    return false;
  }

  const Eigen::Matrix3d rotation = matrix.block<3, 3>(0, 0);
  if (!rotation.isUnitary(1e-6)) {
    return false;
  }
  if (double det = rotation.determinant();
      std::abs(std::abs(det) - 1.0) > 1e-6) {
    return false;
  }
  return true;
}

inline void
geometryTransformToEigenMatrix(const geometry_msgs::msg::Transform &t,
                               Eigen::Matrix4d &m) {
  m = Eigen::Matrix4d::Identity();

  Eigen::Quaterniond orientation;
  orientation.coeffs() << t.rotation.x, t.rotation.y, t.rotation.z,
      t.rotation.w;
  const Eigen::Quaterniond orientation_n = orientation.normalized();
  const Eigen::Matrix3d rotation_matrix = orientation_n.toRotationMatrix();
  m.topLeftCorner(3, 3) = rotation_matrix;

  Eigen::Vector3d translation_vector;
  translation_vector << t.translation.x, t.translation.y, t.translation.z;
  m.topRightCorner(3, 1) = translation_vector;
}

inline void eigenMatrixToGeometryTransform(const Eigen::Matrix4d &m,
                                           geometry_msgs::msg::Transform &t) {
  const Eigen::Matrix3d rotation_matrix = m.topLeftCorner(3, 3);
  Eigen::Vector3d translation_vector = m.topRightCorner(3, 1);
  Eigen::Quaterniond quat(rotation_matrix);

  t.translation.x = translation_vector[0];
  t.translation.y = translation_vector[1];
  t.translation.z = translation_vector[2];
  t.rotation.x = quat.x();
  t.rotation.y = quat.y();
  t.rotation.z = quat.z();
  t.rotation.w = quat.w();
}

inline void getSE3Inverse(const Eigen::Matrix4d &m, Eigen::Matrix4d &inverse) {
  const Eigen::Matrix3d rotation_inverse = m.block<3, 3>(0, 0).transpose();
  const Eigen::Vector3d translation_inverse =
      -rotation_inverse * m.topRightCorner(3, 1);

  inverse.setIdentity();
  inverse.block<3, 3>(0, 0) = rotation_inverse;
  inverse.col(3).head<3>() = translation_inverse;
}

inline void eigenMatrixToGeometryPose(Eigen::Matrix4d m,
                                      geometry_msgs::msg::Pose &p) {
  const Eigen::Matrix3d rotation_matrix = m.topLeftCorner(3, 3);
  Eigen::Vector3d translation_vector = m.topRightCorner(3, 1);
  Eigen::Quaterniond quat(rotation_matrix);

  p.position.x = translation_vector[0];
  p.position.y = translation_vector[1];
  p.position.z = translation_vector[2];
  p.orientation.x = quat.x();
  p.orientation.y = quat.y();
  p.orientation.z = quat.z();
  p.orientation.w = quat.w();
}

inline void
frankaPoseArrayToEigenMatrix(const std::array<double, 16> &pose_array,
                             Eigen::Matrix4d &m) {
  m = Eigen::Map<const Eigen::Matrix4d>(pose_array.data(), 4, 4);
}

inline void eigenMatrixToFrankaPoseArray(const Eigen::Matrix4d &m,
                                         std::array<double, 16> &pose_array) {
  Eigen::Map<Eigen::Matrix<double, 16, 1>>(pose_array.data()) = m.reshaped();
}

inline void geometryPoseToEigenMatrix(const geometry_msgs::msg::Pose &pose,
                                      Eigen::Matrix4d &m) {
  m = Eigen::Matrix4d::Identity();

  Eigen::Quaterniond orientation;
  orientation.coeffs() << pose.orientation.x, pose.orientation.y,
      pose.orientation.z, pose.orientation.w;
  const Eigen::Quaterniond orientation_n = orientation.normalized();
  const Eigen::Matrix3d rotation_matrix = orientation_n.toRotationMatrix();
  m.topLeftCorner(3, 3) = rotation_matrix;

  Eigen::Vector3d translation_vector;
  translation_vector << pose.position.x, pose.position.y, pose.position.z;
  m.topRightCorner(3, 1) = translation_vector;
}

/**
 * @brief Transforms end-effector pose relatively to a local frame using given
 * transformation matrices.
 *
 * This function computes the global pose of the end-effector in the origin
 * frame by combining the given transformation in local frame and the current
 * end-effector pose in the global frame.
 *
 * @param o_T_eec The transformation matrix from the origin frame (o) to the
 * current end-effector frame (ee_c).
 * @param lc_T_lg The transformation matrix from the current local frame (lc) to
 * the goal local frame (lg).
 * @param o_T_eeg The output transformation matrix from the origin frame (o) to
 * the goal end-effector frame (ee_g).
 */
inline void localTransformToGlobalPose(const Eigen::Matrix4d &o_T_eec,
                                       const Eigen::Matrix4d &lc_T_lg,
                                       Eigen::Matrix4d &o_T_eeg) {
  Eigen::Matrix4d lc_T_o = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d o_T_lc = Eigen::Matrix4d::Identity();
  lc_T_o.topRightCorner(3, 1) = -o_T_eec.topRightCorner(3, 1);
  o_T_lc.topRightCorner(3, 1) = o_T_eec.topRightCorner(3, 1);

  const Eigen::Matrix4d lc_T_eec = lc_T_o * o_T_eec;
  o_T_eeg = o_T_lc * lc_T_lg * lc_T_eec; // lc_T_eec == lg_T_eeg
}

inline std::string getPackageFilePath(const std::string &package_name,
                                      const std::string &local_path) {
  const std::string share_dir =
      ament_index_cpp::get_package_share_directory(package_name);

  std::string file_path = share_dir + local_path;

  return file_path;
}

// void PInverse(const Eige::MatrixXd& M, Eigen::Matrix& M_inv, double
// epsilon=0.00025);
inline void PInverse(const Eigen::MatrixXd &M, Eigen::MatrixXd &M_inv,
                     double epsilon = 0.00025) {
  Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeFullU |
                                               Eigen::ComputeFullV);
  Eigen::JacobiSVD<Eigen::MatrixXd>::SingularValuesType singular_vals =
      svd.singularValues();

  Eigen::MatrixXd S_inv = M;
  S_inv.setZero();
  for (int i = 0; i < singular_vals.size(); i++) {
    if (singular_vals(i) < epsilon) {
      S_inv(i, i) = 0.;
    } else {
      S_inv(i, i) = 1. / singular_vals(i);
    }
  }
  M_inv = Eigen::MatrixXd(svd.matrixV() * S_inv * svd.matrixU().transpose());
}

} // namespace minder1_franka_interface
