// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#pragma once

#include <rclcpp/rclcpp.hpp>

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <Eigen/Dense>
#include <deque>
namespace minder1_franka_interface {

constexpr int kChannels = 6;
constexpr int kDataIndex = 6;
constexpr int kDataLength = 4;
constexpr int kPackageLength = 31;
constexpr int kBufferSize = 4096;
class LowPassFilter{
public:
  //constructors
  LowPassFilter() = delete;
  LowPassFilter(
    const double &iCutOffFrequency,
    const double &iDeltaTime,
    const size_t &num_channels,
    const rclcpp::Logger &logger);
  //functions
  Eigen::VectorXd update(const Eigen::VectorXd &input);
  Eigen::VectorXd update(const Eigen::VectorXd &input, const double &iCutOffFrequency, const double &iDeltaTime);
  Eigen::VectorXd getOutput() const {return output_;};
  void reconfigureFilter(const double &iCutOffFrequency, const double &iDeltaTime);
private:
  size_t num_channels_;
  Eigen::VectorXd output_;
  double ePow_;
  rclcpp::Logger logger_;
};
////////////////////////////////////////////////////////////////////////////////////////////
class MeanFilter {
public:
  //constructors
  MeanFilter() = delete;
  MeanFilter(const size_t &windowSize, const size_t &numChannels, const rclcpp::Logger &logger);
  Eigen::VectorXd update(const Eigen::VectorXd &input);
  Eigen::VectorXd getOutput() const {return output_;};
  void reconfigureFilter(const size_t &window_size);
private:
  size_t windowSize_;
  size_t numChannels_;
  std::vector<std::deque<double>> history_;
  Eigen::VectorXd output_;
  rclcpp::Logger logger_;
};
////////////////////////////////////////////////////////////////////////////////////////////
class GravityCompensationParams final {
public:
  GravityCompensationParams() = default;

  ~GravityCompensationParams() = default;

  // set/get the F/T sensor bias
  // used to 'zero' the F/T sensor signal
  void setBias(const Eigen::Matrix<double, 6, 1> &bias);
  Eigen::Matrix<double, 6, 1> getBias() const;

  // set/get the mass of the gripper
  // used for compensating gravity
  void setGripperMass(const double &gripper_mass);
  double getGripperMass() const;

  // set/get the COM of the gripper
  // Used for compensating gravity.
  // Compensation assumes that the gripper COM is fixed
  // with respect to the F/T sensor
  void setGripperCOM(const Eigen::Vector3d &gripper_com);
  Eigen::Vector3d getGripperCOM() const;

private:
  // 6 element bias vector
  Eigen::Matrix<double, 6, 1> bias_;

  // the mass of the gripper
  double gripper_mass_;

  // (fixed) pose of the center of mass of the gripper
  // with respect to the F/T sensor
  Eigen::Vector3d gripper_com_;
};
////////////////////////////////////////////////////////////////////////////////////////////
class GravityCompensator final {
public:
  explicit GravityCompensator(const GravityCompensationParams &params);

  ~GravityCompensator() = default;

  // Compensate for the weight of the gripper.
  // Assumes that the gripper has fixed mass and COM
  // relative to F/T sensor.
  bool compensate(const Eigen::VectorXd &ft_raw, const Eigen::Vector3d &gravity,
                  Eigen::VectorXd &ft_compensated) const;

private:
  GravityCompensationParams compensation_params_;
};
////////////////////////////////////////////////////////////////////////////////////////////
class SRIInterface {
public:
  SRIInterface(const std::string &sensor_ip, const rclcpp::Logger &logger,
               const double &mass, const Eigen::Vector3d &com,
               const Eigen::VectorXd &bias,
               const Eigen::Vector3d &sensor_pos_to_flange,
               const double &sensor_angleZ_to_flange,
               const size_t &freq, const size_t &window_size);
  ~SRIInterface();

  bool sendData(const std::string &data) const;

  void getCompensatedReadings(const Eigen::Vector3d &gravity,
                              Eigen::VectorXd &readings, const bool &is_filtered) const;

  void getRawReadings(Eigen::VectorXd &readings) const;

  void getFilteredReadings(Eigen::VectorXd &readings_filtered) const;

  bool updateReadingsOnce() const;

  void reconfigureFilter(const size_t &freq, const size_t &window_size) const;

  Eigen::Matrix4d getSensorToFlangeMatrix() const;

  Eigen::Vector3d getSensorPosToFlange() const;

  double getSensorAngleZToFlange() const;

  size_t getFreq() const;

  size_t getWindowSize() const;

  // bool readReceiveBuffer(Eigen::VectorXd &readings) const;
  // std::string read() const;
private:
  std::shared_ptr<std::string> sensor_ip_;

  rclcpp::Logger logger_;

  std::shared_ptr<int> socket_;

  std::shared_ptr<sockaddr_in> server_;

  std::shared_ptr<Eigen::VectorXd> readings_;

  std::shared_ptr<Eigen::VectorXd> readings_filtered_;

  std::shared_ptr<GravityCompensator> compensator_;

  std::shared_ptr<LowPassFilter> lowpass_filter_;

  std::shared_ptr<MeanFilter> mean_filter_;

  std::shared_ptr<Eigen::Matrix4d> sensor_to_flange_;

  std::shared_ptr<Eigen::Vector3d> sensor_pos_to_flange_;

  std::shared_ptr<double> sensor_angleZ_to_flange_;

  size_t freq_;

  size_t window_size_;

  bool setup();

  bool parseReadings(Eigen::VectorXd &readings) const;

  static float hexToFloat(const uint32_t &hexValue) {
    float floatValue;
    std::memcpy(&floatValue, &hexValue, sizeof(floatValue));
    return floatValue;
  }

  static unsigned int combine(const unsigned char &v1, const unsigned char &v2,
                              const unsigned char &v3, const unsigned char &v4,
                              const bool &little_endian = true) {
    unsigned int combined;
    if (little_endian) {
      combined = static_cast<uint16_t>(v4) << 24 |
                 static_cast<uint16_t>(v3) << 16 |
                 static_cast<uint16_t>(v2) << 8 | static_cast<uint16_t>(v1);
    } else {
      combined = static_cast<uint16_t>(v1) << 24 |
                 static_cast<uint16_t>(v2) << 16 |
                 static_cast<uint16_t>(v3) << 8 | static_cast<uint16_t>(v4);
    }
    return combined;
  }
};

} // namespace minder1_franka_interface