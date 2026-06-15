#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "minder1_franka_interface/control_interfaces.hpp"
#include "minder1_franka_interface/control_options.hpp"
#include "minder1_franka_interface/franka_gripper_interface.hpp"

namespace minder1_franka_interface {
    class ControlErrorTester : public rclcpp::Node {
    public:
        using PoseStamped = geometry_msgs::msg::PoseStamped;
        using ControlError = minder1_msgs::msg::ControlError;

        ControlErrorTester() = delete;
        ControlErrorTester(const double &publish_reriod, const int &point_num, const double radius): Node("control_error_tester"),
        publish_period_(publish_reriod), point_num_(point_num), radius_(radius), logger_(this->get_logger()) {
            counter_ = 0;
            first_start = true;
            test_point_num = 0;
            position_error = 0.;
            angle_error = 0.;

            cartesian_pose_cmd_publisher_ = this->create_publisher<PoseStamped>
            ("/right_arm/control_interface/external_pose_commands", 10);

            cartesian_pose_subscriber_ = this->create_subscription<PoseStamped>
            ("/right_arm/control_interface/pose", 10, [this](const PoseStamped &msg) { poseCb(msg); });

            control_error_subscriber_ = this->create_subscription<ControlError>
            ("right_arm/control_interface/control_error", 10, [this](const ControlError &msg) {controlErrorCb(msg);});

        };

        void publishCartesianPoseCmd() {
            while (rclcpp::ok()) {
                if (counter_ >= point_num_) {
                    RCLCPP_INFO(this->get_logger(), "All %d positions have been completed", counter_);
                    return;
                }
                if (counter_ < point_num_ && !first_start) {
                    double angle = 2 * M_PI * static_cast<double>(counter_) / static_cast<double>(point_num_);
                    if (angle > 2 * M_PI) {
                        angle -= 2 * M_PI;
                    }
                    double delta_y = radius_ * (1 - std::cos(angle));
                    double delta_z = radius_ * std::sin(angle);
                    target_pose_to_regulate_ = initial_pose_;
                    target_pose_to_regulate_(1, 3) += delta_y;
                    target_pose_to_regulate_(2, 3) += delta_z;
                    auto pose_msg = PoseStamped();
                    eigenMatrixToGeometryPose(target_pose_to_regulate_, pose_msg.pose);
                    pose_msg.header.stamp = this->get_clock()->now();
                    pose_msg.header.frame_id = "base_link";
                    cartesian_pose_cmd_publisher_->publish(pose_msg);
                    RCLCPP_INFO(this->get_logger(), "Current point number: %d", counter_);
                    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000*publish_period_)));
                    counter_++;
                }
            }
        }

    private:
        double publish_period_;
        double radius_;
        int point_num_;
        int counter_;
        unsigned int test_point_num;
        bool first_start;
        double position_error;
        double angle_error;

        Eigen::Matrix4d target_pose_to_regulate_;
        Eigen::Matrix4d initial_pose_;

        rclcpp::Logger logger_;

        rclcpp::Subscription<ControlError>::SharedPtr control_error_subscriber_;
        rclcpp::Publisher<PoseStamped>::SharedPtr cartesian_pose_cmd_publisher_;
        rclcpp::Subscription<PoseStamped>::SharedPtr cartesian_pose_subscriber_;

        void poseCb(const PoseStamped &msg) {
            if (first_start) {
                geometryPoseToEigenMatrix(msg.pose, initial_pose_);
                first_start = false;
            }
        };

        void controlErrorCb(const ControlError &msg)  {
            if (counter_ >= point_num_) {
                return;
            }
            test_point_num++;
            position_error += msg.position_error;
            angle_error += msg.angle_error;
            double average_position_error = position_error / test_point_num;
            double average_angle_error = angle_error / test_point_num;
            RCLCPP_INFO(this->get_logger(), "Average position error: %f", average_position_error);
            RCLCPP_INFO(this->get_logger(), "Average angle error: %f", average_angle_error);
        }

    };
}
using namespace minder1_franka_interface;
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    if (argc != 4) {
        std::cerr << "Usage: " << argv[0] << " <publish_period> "
                  << "<point_num> <radius>" << std::endl
                  << "publish rate is in [second]." << std::endl
                  << "radius is in [m]." << std::endl;
        return -1;
    }
    double publish_period =  std::stod(argv[1]);
    double point_num = std::stod(argv[2]);
    double radius = std::stod(argv[3]);

    std::cout << "WARNING: This example will move the robot! "
                  << "Please make sure to have the user stop button at hand!" << std::endl
                  << "Press Enter to continue..." << std::endl;
    std::cin.ignore();

    rclcpp::executors::MultiThreadedExecutor executor;

    std::shared_ptr<ControlErrorTester> control_error_tester =
        std::make_shared<ControlErrorTester>(publish_period, point_num, radius);

    std::thread arm_publish_cartesian_pose_thread = std::thread(&ControlErrorTester::publishCartesianPoseCmd,
                                                                control_error_tester);
    executor.add_node(control_error_tester);



    executor.spin();

    arm_publish_cartesian_pose_thread.join();
    rclcpp::shutdown();
    return 0;
}


