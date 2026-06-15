// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "minder1_franka_interface/sri_interface.hpp"

#include <Eigen/Dense>

using namespace Eigen;
using namespace minder1_franka_interface;

Eigen::VectorXd computeCompensation(const VectorXd &xUp, const VectorXd &xDown,
                                    const VectorXd &yUp, const VectorXd &yDown,
                                    const VectorXd &zUp,
                                    const VectorXd &zDown) {
  // Compensation matrix
  MatrixXd A(6, 6);
  // Compensation vector
  VectorXd b(6);

  A.row(0) = xUp + xDown;
  A.row(1) = yUp + yDown;
  A.row(2) = zUp + zDown;
  A.row(3) = xUp - xDown;
  A.row(4) = yUp - yDown;
  A.row(5) = zUp - zDown;

  b.setZero();

  VectorXd compensation = A.colPivHouseholderQr().solve(b);

  return compensation;
}

void printMatrix4d(const Eigen::Matrix4d& mat, const std::string& name = "Matrix4d") {
  std::cout << name << " = [\n";
  for (int i = 0; i < 4; ++i) {
    std::cout << "  ";
    for (int j = 0; j < 4; ++j) {
      std::cout << mat(i, j);
      if (j < 3) std::cout << ", ";
    }
    std::cout << "\n";
  }
  std::cout << "]" << std::endl;
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto nh = rclcpp::Node::make_shared("minder1_franka_debug_sri");

  // const SRIInterface left_sri_interface("192.168.0.111", nh->get_logger(), 0,
  //                                  Eigen::Vector3d::Zero(),
  //                                  Eigen::VectorXd::Zero(kChannels),
  //                                  Eigen::Vector3d(0, 0, 0), 0,
  //                                  200, 10);
  const SRIInterface right_sri_interface("192.168.0.111", nh->get_logger(), 0,
                                   Eigen::Vector3d::Zero(),
                                   Eigen::VectorXd::Zero(kChannels),
                                   Eigen::Vector3d(0, 0, 0.0265),
                                   -3.0 * M_PI / 4.0,
                                   200, 10);

  // Change sensor's IP address
  // sri_interface.sendData("AT+EIP=192.168.0.112\r\n");

  // Set sampling rate (up to 2k hz)
  // sri_interface.sendData("AT+SMPF=300\r\n");

  // left_sri_interface.sendData("AT+EMAC=?\r\n");
  // RCLCPP_INFO_STREAM(nh->get_logger(), left_sri_interface.read());

  //left_sri_interface.sendData("AT+EMAC=12-13-14-15-16-20\r\n");
  //RCLCPP_INFO_STREAM(nh->get_logger(), left_sri_interface.read());

  rclcpp::Rate loop_rate(2);

  while (rclcpp::ok()) {
    // if (!left_sri_interface.updateReadingsOnce()) {
    //   continue;
    // }
    if (!right_sri_interface.updateReadingsOnce()) {
      continue;
    }

    VectorXd readings;
    // left_sri_interface.getRawReadings(readings);
    // RCLCPP_INFO_STREAM(nh->get_logger(), "L" << readings.transpose());

    right_sri_interface.getFilteredReadings(readings);
    RCLCPP_INFO_STREAM(nh->get_logger(), "R" << readings.transpose());

    loop_rate.sleep();
  }

  rclcpp::shutdown();
  return 0;
}
