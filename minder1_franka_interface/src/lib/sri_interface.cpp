// Copyright (c) 2024. SOTA Robotics (HK) Limited.

#include <utility>

#include "minder1_franka_interface/sri_interface.hpp"

namespace minder1_franka_interface {
  /**
   * @brief construct a new LowPassFilter object
   *
   * @param iCutOffFrequency cutoff frequency of the lowpass filter, >0
   * @param iDeltaTime duration time between each two continuous update steps
   * @param num_channels number of channels of the lowpass filter, >0
   * @param logger
   *
   * @throws std::invalid_argument
   */
LowPassFilter::LowPassFilter(
  const double &iCutOffFrequency,
  const double &iDeltaTime,
  const size_t &num_channels,
  const rclcpp::Logger &logger): logger_(logger){
  if (num_channels <= 0) {
    RCLCPP_ERROR(logger_, "Error: A LowPassFilter instance has been configured with non-positive number of channels.");
    throw std::invalid_argument("num_channels must be positive.");
  } else {
    num_channels_ = num_channels;
  }
  output_ = Eigen::VectorXd::Zero(num_channels_);
  ePow_ = 1-exp(-iDeltaTime * 2 * M_PI * iCutOffFrequency);
  if (iCutOffFrequency <= 0) {
    RCLCPP_ERROR(logger_, "Error: A LowPassFilter instance has been configured with 0 Hz as cut-off frequency.");
    ePow_ = 0;
  }
  if (iDeltaTime <= 0) {
    RCLCPP_ERROR(logger_, "Error: A LowPassFilter instance has been configured with 0 s as delta time.");
    ePow_ = 0;
  }
}

Eigen::VectorXd LowPassFilter::update(const Eigen::VectorXd &input) {
  return output_ += (input - output_) * ePow_;
}

Eigen::VectorXd LowPassFilter::update(
  const Eigen::VectorXd &input,
  const double &iCutOffFrequency,
  const double &iDeltaTime) {
  reconfigureFilter(iCutOffFrequency, iDeltaTime);
  return output_ += (input - output_) * ePow_;
}

void LowPassFilter::reconfigureFilter(const double &iCutOffFrequency, const double &iDeltaTime) {
  ePow_ = 1-exp(-iDeltaTime * 2 * M_PI * iCutOffFrequency);
  if (iCutOffFrequency <= 0) {
    RCLCPP_ERROR(logger_, "Error: A LowPassFilter instance has been configured with 0 Hz as cut-off frequency.");
    ePow_ = 0;
  }
  if (iDeltaTime <= 0) {
    RCLCPP_ERROR(logger_, "Error: A LowPassFilter instance has been configured with 0 s as delta time.");
    ePow_ = 0;
  }
}
////////////////////////////////////////////////////////////////////////////////////////////
MeanFilter::MeanFilter(const size_t &windowSize, const size_t &numChannels, const rclcpp::Logger &logger)
  : windowSize_(windowSize), numChannels_(numChannels), logger_(logger) {
  if (windowSize <= 0) {
    RCLCPP_ERROR(logger_, "Error: Window size of mean filter must be greater than 0.");
    throw std::invalid_argument("Window size must be greater than 0.");
  }
  if (numChannels <= 0) {
    RCLCPP_ERROR(logger_, "Error: A MeanFilter instance has been configured with non-positive number of channels.");
    throw std::invalid_argument("num_channels must be positive.");
  }
  history_.resize(numChannels);
  for (size_t i = 0; i < numChannels; i++) {
    history_[i] = std::deque<double>(1, 0.0);
  }
  output_ = Eigen::VectorXd::Zero(numChannels);
}

Eigen::VectorXd MeanFilter::update(const Eigen::VectorXd &input) {
  if (input.size() != numChannels_) {
    RCLCPP_ERROR(logger_, "MeanFilter: Input size doesn't match the number of channels.");
    throw std::invalid_argument("Input size must match the number of channels");
  }
  for (size_t i = 0; i < numChannels_; i++) {
    history_[i].push_back(input[i]);
    if (history_[i].size() > windowSize_) {
      history_[i].pop_front();
    }
    output_[i] = std::accumulate(history_[i].begin(), history_[i].end(), 0.0) / history_[i].size();
  }
  return output_;
}

void MeanFilter::reconfigureFilter(const size_t &window_size) {
  if (window_size <= 0) {
    RCLCPP_ERROR(logger_, "Error: Window size of mean filter must be greater than 0.");
    throw std::invalid_argument("Window size must be greater than 0.");
  }
  if (window_size <= windowSize_) {
    windowSize_ = window_size;
    for (size_t i = 0; i < numChannels_; i++) {
      while (history_[i].size() > window_size) {
        history_[i].pop_front();
      }
    }
  }
  else {
    windowSize_ = window_size;
  }
  for (size_t i = 0; i < numChannels_; i++) {
    assert(history_[i].size() <= windowSize_);
  }
}
////////////////////////////////////////////////////////////////////////////////////////////
void GravityCompensationParams::setBias(
    const Eigen::Matrix<double, 6, 1> &bias) {
  bias_ = bias;
}

void GravityCompensationParams::setGripperMass(const double &gripper_mass) {
  gripper_mass_ = gripper_mass;
}

void GravityCompensationParams::setGripperCOM(
    const Eigen::Vector3d &gripper_com) {
  gripper_com_ = gripper_com;
}

double GravityCompensationParams::getGripperMass() const {
  return gripper_mass_;
}

Eigen::Matrix<double, 6, 1> GravityCompensationParams::getBias() const {
  return bias_;
}

Eigen::Vector3d GravityCompensationParams::getGripperCOM() const {
  return gripper_com_;
}
////////////////////////////////////////////////////////////////////////////////////////////
GravityCompensator::GravityCompensator(
    const GravityCompensationParams &params) {
  compensation_params_ = params;
}

bool GravityCompensator::compensate(const Eigen::VectorXd &ft_raw,
                                    const Eigen::Vector3d &gravity,
                                    Eigen::VectorXd &ft_compensated) const {
  const auto ft_zeroed = ft_raw - compensation_params_.getBias();
  const double gripper_mass = compensation_params_.getGripperMass();

  Eigen::Matrix<double, 6, 1> gripper_wrench_eigen;
  gripper_wrench_eigen.topRows(3) = gravity * gripper_mass;

  // grab the gripper_com
  auto gripper_com_tf = compensation_params_.getGripperCOM();

  // compute torque generated by weight of the gripper
  Eigen::Vector3d gripper_force_eigen = gripper_wrench_eigen.topRows(3);
  Eigen::Vector3d gripper_torque_eigen =
      gripper_com_tf.cross(gripper_force_eigen);
  gripper_wrench_eigen.bottomRows(3) = gripper_torque_eigen;

  // compensate force & torque
  ft_compensated = ft_zeroed - gripper_wrench_eigen;

  return true;
}
////////////////////////////////////////////////////////////////////////////////////////////
SRIInterface::SRIInterface(const std::string &sensor_ip,
                           const rclcpp::Logger &logger, const double &mass,
                           const Eigen::Vector3d &com,
                           const Eigen::VectorXd &bias,
                           const Eigen::Vector3d &sensor_pos_to_flange = Eigen::Vector3d(0.0, 0.0, 0.0265),
                           const double &sensor_angleZ_to_flange = -3 * M_PI / 4.0,
                           const size_t &freq = 200,
                           const size_t &window_size = 10)
                           :  logger_(logger) {
  sensor_ip_ = std::make_shared<std::string>(sensor_ip);
  socket_ = std::make_shared<int>(-1);
  server_ = std::make_shared<sockaddr_in>();

  readings_ = std::make_shared<Eigen::VectorXd>();
  readings_->resize(kChannels);
  *readings_ = Eigen::VectorXd::Zero(kChannels);

  readings_filtered_ = std::make_shared<Eigen::VectorXd>();
  readings_filtered_->resize(kChannels);
  *readings_filtered_ = Eigen::VectorXd::Zero(kChannels);

  GravityCompensationParams gravity_compensation_params;
  gravity_compensation_params.setGripperMass(mass);
  gravity_compensation_params.setGripperCOM(com);
  gravity_compensation_params.setBias(bias);
  compensator_ =
      std::make_shared<GravityCompensator>(gravity_compensation_params);

  freq_ = freq;

  window_size_ = window_size;

  lowpass_filter_ = std::make_shared<LowPassFilter>(freq_, 1.0 / freq_, kChannels, logger_);

  mean_filter_ = std::make_shared<MeanFilter>(window_size_, kChannels, logger_);

  sensor_pos_to_flange_ = std::make_shared<Eigen::Vector3d>();
  *sensor_pos_to_flange_ = sensor_pos_to_flange;

  sensor_angleZ_to_flange_ = std::make_shared<double>();
  *sensor_angleZ_to_flange_ = sensor_angleZ_to_flange;

  // Calculate the transform matrix of sensor_to_flange
  Eigen::Matrix3d const rotation_sensor_to_flange =
      Eigen::AngleAxisd(sensor_angleZ_to_flange, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  sensor_to_flange_ = std::make_shared<Eigen::Matrix4d>();
  sensor_to_flange_->setIdentity();
  sensor_to_flange_->block<3, 3>(0, 0) = rotation_sensor_to_flange;
  sensor_to_flange_->block<3, 1>(0, 3) = sensor_pos_to_flange;

  if (!setup()) {
    RCLCPP_ERROR(logger_, "Failed to set up SRI interface");
    throw std::runtime_error("");
  }

  RCLCPP_INFO(logger_, "SRI interface initialized");
}

SRIInterface::~SRIInterface() { close(*socket_); }

bool SRIInterface::setup() {
  if (*socket_ == -1) {
    *socket_ = socket(AF_INET, SOCK_STREAM, 0);
    if (*socket_ == -1) {
      RCLCPP_ERROR(logger_, "Could not create socket");
    }
  }

  if (inet_addr(sensor_ip_->c_str()) == -1) {
    hostent *he;
    if ((he = gethostbyname(sensor_ip_->c_str())) == nullptr) {
      RCLCPP_ERROR(logger_, "Failed to resolve hostname");
      return false;
    }
    auto **addr_list = reinterpret_cast<struct in_addr **>(he->h_addr_list);
    for (int i = 0; addr_list[i] != nullptr; i++) {
      server_->sin_addr = *addr_list[i];
      break;
    }
  } else {
    server_->sin_addr.s_addr = inet_addr(sensor_ip_->c_str());
  }
  server_->sin_family = AF_INET;
  server_->sin_port = htons(4008);
  if (connect(*socket_, reinterpret_cast<sockaddr *>(&*server_),
              sizeof(*server_)) < 0) {
    RCLCPP_ERROR(logger_, "Could not connect to host");
    return false;
  }

  timeval timeout{};
  timeout.tv_sec = 2; // 2 seconds timeout
  timeout.tv_usec = 0;
  setsockopt(*socket_, SOL_SOCKET, SO_RCVTIMEO, (const char *)&timeout,
             sizeof(timeout));
  return true;
}

void SRIInterface::getRawReadings(Eigen::VectorXd &readings) const {
  readings = *readings_;
}

void SRIInterface::getFilteredReadings(Eigen::VectorXd &readings_filtered) const {
  readings_filtered = *readings_filtered_;
}

void SRIInterface::getCompensatedReadings(const Eigen::Vector3d &gravity,
                                          Eigen::VectorXd &readings, const bool &is_filtered = true) const {
  if (is_filtered) {
    compensator_->compensate(*readings_filtered_, gravity, readings);
  }
  else compensator_->compensate(*readings_, gravity, readings);
}

bool SRIInterface::updateReadingsOnce() const {
  *readings_ = Eigen::VectorXd::Zero(kChannels);
  if (!sendData("AT+GOD\r\n")) {
    return false;
  }
  if (parseReadings(*readings_)) {
    *readings_filtered_ = lowpass_filter_->update(*readings_);
    *readings_filtered_ = mean_filter_->update(*readings_filtered_);
    return true;
  }
  return false;
}

bool SRIInterface::sendData(const std::string &data) const {
  if (*socket_ == -1) {
    return false;
  }

  if (send(*socket_, data.c_str(), strlen(data.c_str()), 0) < 0) {
    RCLCPP_ERROR_STREAM(logger_, "sendData: send failed: " << data);
    return false;
  }
  return true;
}

bool SRIInterface::parseReadings(Eigen::VectorXd &readings) const {
  unsigned char buffer[kBufferSize] = {};

  if (recv(*socket_, buffer, kBufferSize, 0) < 0) {
    RCLCPP_ERROR(logger_, "getReadings: recv failed!");
    return false;
  }

  if (buffer[0] == 0xAA && buffer[1] == 0x55) {
    // The data values start from kDataIndex, which is not kChannels
    int index = kDataIndex;
    for (unsigned int i = 0; i < kChannels; i++) {
      const unsigned int combinedValue =
          combine(buffer[index], buffer[index + 1], buffer[index + 2],
                  buffer[index + 3]);
      const auto reading = hexToFloat(combinedValue);
      readings(i) = reading;
      index += kDataLength;
    }
  }
  return true;
}

void SRIInterface::reconfigureFilter(const size_t &freq, const size_t &window_size) const{
  mean_filter_->reconfigureFilter(window_size);
  lowpass_filter_->reconfigureFilter(freq_, 1.0 / freq_);
}

Eigen::Matrix4d SRIInterface::getSensorToFlangeMatrix() const {
  return *sensor_to_flange_;
}

Eigen::Vector3d SRIInterface::getSensorPosToFlange() const {
  return *sensor_pos_to_flange_;
}

double SRIInterface::getSensorAngleZToFlange() const {
  return *sensor_angleZ_to_flange_;
}

size_t SRIInterface::getFreq() const {
  return freq_;
}

size_t SRIInterface::getWindowSize() const {
  return window_size_;
}
} // namespace minder1_franka_interface