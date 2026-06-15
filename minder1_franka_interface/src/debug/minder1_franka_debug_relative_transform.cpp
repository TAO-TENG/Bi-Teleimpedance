// Copyright (c) 2024. SOTA Robotics (HK) Limited.
#include <chrono>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>

class TransformPublisher : public rclcpp::Node {
public:
  TransformPublisher() : Node("transform_publisher") {
    tf_broadcaster_ =
        this->create_publisher<geometry_msgs::msg::TransformStamped>(
            "/left_arm/control_interface/relative_transform_commands", 10);

    timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                     [this] { broadcastTransform(); });
  }

private:
  void broadcastTransform() {
    geometry_msgs::msg::TransformStamped transform_stamped;

    transform_stamped.header.stamp = this->get_clock()->now();

    transform_stamped.header.frame_id = "world";
    transform_stamped.child_frame_id = "robot";

    if (counter_ >= 2) {
      is_increase_ = false;
    } else if (counter_ <= -2) {
      is_increase_ = true;
    }

    if (is_increase_) {
      counter_++;
    } else {
      counter_--;
    }

    transform_stamped.transform.translation.x = 0.02 * counter_;
    transform_stamped.transform.translation.y = 0;
    transform_stamped.transform.translation.z = 0;

    tf2::Quaternion quat;
    quat.setRPY(0.1 * counter_, 0, 0);
    transform_stamped.transform.rotation.x = quat.x();
    transform_stamped.transform.rotation.y = quat.y();
    transform_stamped.transform.rotation.z = quat.z();
    transform_stamped.transform.rotation.w = quat.w();

    tf_broadcaster_->publish(transform_stamped);
  }

  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr
      tf_broadcaster_;

  rclcpp::TimerBase::SharedPtr timer_;

  int counter_{0};
  bool is_increase_{true};
};

int main(int argc, char *argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TransformPublisher>());
  rclcpp::shutdown();
  return 0;
}