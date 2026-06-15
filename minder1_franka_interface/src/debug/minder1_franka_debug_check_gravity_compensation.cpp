/*
 * @file: minder1_franka_debug_check_gravity_compensation.cpp
 * @author: dianxi
 * @date: 6/26/25
 * @brief: ${DESCRIPTION}
 */

//
// Created by dianxi on 6/26/25.
//
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include <fstream>
#include <iostream>
#include <yaml-cpp/yaml.h>

#include <franka_msgs/action/grasp.hpp>
#include <franka_msgs/action/homing.hpp>
#include <franka_msgs/action/move.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/wrench_stamped.hpp>

#include <minder1_msgs/action/execute_joint_positions.hpp>

#include "minder1_franka_interface/sri_interface.hpp"
#include "minder1_franka_interface/utils.hpp"

using namespace std::chrono_literals;
using namespace std::placeholders;
using namespace minder1_franka_interface;

using EJP = minder1_msgs::action::ExecuteJointPositions;
using GoalHandleEJP = rclcpp_action::ClientGoalHandle<EJP>;

using PoseStamped = geometry_msgs::msg::PoseStamped;
using WrenchStamped = geometry_msgs::msg::WrenchStamped;

std::vector<std::vector<double>> joint_positions_left = {
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.34379, -0.111267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.04379, 0.311267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.74379, 0.711267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.44379, 1.111267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.14379, 1.511267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 0.84379, 1.811267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 1.3, 2.111267},
    {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.64379, 0.311267},
    {-0.208357, 0.069989, 0.611, -1.62, 0.197, 2.262, -0.440},
    {-0.208357, 0.069989, 0.611, -1.62, 0.297, 2.562, 0.0},
    {-0.208357, 0.069989, 0.611, -1.62, 0.397, 2.862, 0.4},
    {-0.208357, 0.069989, 0.611, -1.62, 0.497, 3.162, 0.8},
    {-0.208357, 0.069989, 0.611, -1.62, 0.597, 3.462, 1.2},
    {-0.208357, 0.069989, 0.611, -1.62, 0.697, 3.762, 1.6},
    {-0.208357, 0.069989, 0.611, -1.62, -0.834, 2.842, -0.44},
    {-0.208357, 0.069989, 0.611, -1.62, -0.834, 3.142, 0.0},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -1.5},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -1.2},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -0.9},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -0.6},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, -0.3},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.0},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.3},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.6},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 0.9},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 1.2},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 1.5},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 1.8},
    {-0.208357, 0.069989, 0.611, -2.136, 0.926, 4.322, 2.1},
  };
std::vector<std::vector<double>> joint_positions_right = {
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.62079, 1.23413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.92079, 1.63413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 3.32079, 2.03413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 3.62079, 2.43413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 4.0, 2.73413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 4.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 2.0, 0.43413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 1.7, 0.03413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 1.4, -0.4},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 1.0, -0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.45772, 0.7, -1.13413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -2.0, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -2.3, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -2.65, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -1.1, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -0.7, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -0.4, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, -0.1, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 0.25, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 0.65, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.4, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.7, 2.32079, 0.83413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, 0.5413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, 0.2413},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -0.2},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -0.6},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -1.0},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -1.4},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -1.8},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -2.1},
    {0.0902911 , 0.11289, 0.0127022, -1.53814, 1.0, 2.32079, -2.5},
};

namespace check_gravity_compensation {
// Function to find out if the arm to which the sensor is attached is the leader or follower arm.
bool find_out_arm_type(bool &is_leader_arm) {
    std::string user_input;
    std::cout << "Is this the leader arm? (y/n or yes/no): ";
    std::cin >> user_input;

    // Convert user input to lowercase
    for (auto& c : user_input) {
        c = std::tolower(c);
    }

    if (user_input == "y" || user_input == "yes") {
        is_leader_arm = true;
        return true;
    } else if (user_input == "n" || user_input == "no") {
        is_leader_arm = false;
        return true;
    } else {
        std::cerr << "Invalid input. Please enter 'y'/'yes' or 'n'/'no'." << std::endl;
        return false;
    }
}
bool find_out_arm_side(bool &is_left_arm) {
    std::string user_input;
    std::cout << "Is this the left arm? (y/n or yes/no): ";
    std::cin >> user_input;

    // Convert user input to lowercase
    for (auto& c : user_input) {
        c = std::tolower(c);
    }
    if (user_input == "y" || user_input == "yes") {
        is_left_arm = true;
        return true;
    } else if (user_input == "n" || user_input == "no") {
        is_left_arm = false;
        return true;
    } else {
        std::cerr << "Invalid input. Please enter 'y'/'yes' or 'n'/'no'." << std::endl;
        return false;
    }
}

class sensor_calibration_result_checker final : public rclcpp::Node {
public:
    sensor_calibration_result_checker(
        const std::string &name_space,
        const double &mass,
        const Eigen::Vector3d &com,
        const Eigen::VectorXd &bias,
        const Eigen::Vector3d &sensor_pos_to_flange,
        const double &sensor_angleZ_to_flange,
        const size_t &freq,
        const size_t &window_size
        ) : Node("sensor_calibration_result_checker") {
        name_space_ = name_space;

        loop_rate_ = std::make_shared<rclcpp::Rate>(freq);

        std::string action_name = "/" + name_space + "/control_interface/execute/joint/positions";
        arm_client_ptr_ = rclcpp_action::create_client<EJP>(
            this->get_node_base_interface(), this->get_node_graph_interface(),
            this->get_node_logging_interface(),
            this->get_node_waitables_interface(),
            action_name);

        options_ = std::make_shared<rclcpp_action::Client<EJP>::SendGoalOptions>();

        execution_done_ = std::make_shared<bool>(false);
        continue_ = std::make_shared<bool>(false);

        std::string topic_name = "/" + name_space + "/control_interface/sensor_wrench_filtered";
        wrench_stamped_subscriber_ = this->create_subscription<WrenchStamped>(
            topic_name, 10, [this](const WrenchStamped &msg) {int test = 0;});
    }

    static void buildArmGoal(const std::string &group_name, const int &goal_type,
                         const std::vector<double> &goal_positions,
                         EJP::Goal &goal_msg){
        goal_msg.group_name = group_name;
        goal_msg.goal_type = goal_type;
        goal_msg.goal_positions = goal_positions;
        goal_msg.tolerance = EJP::Goal::DEFAULT_TOL;
    }

    bool sendArmGoal(const EJP::Goal &goal_msg) const {
        RCLCPP_INFO(this->get_logger(), "On sending goals");
        // DO NOT add const to these options

        if (!arm_client_ptr_->wait_for_action_server(1s)) {
            return false;
        }

        // Create promises and futures for synchronization
        std::promise<bool> promise;
        std::future<bool> future = promise.get_future();

        // Once set_value is called, the future associated with this promise becomes
        // ready.
        options_->result_callback =
            [this, &promise](const GoalHandleEJP::WrappedResult &result) {
                ArmResultCb(result);
                promise.set_value(*execution_done_);
        };

        // The future returned by async_send_goal is not helpful
        arm_client_ptr_->async_send_goal(goal_msg, *options_);

        // Wait for future
        future.wait();
        if (*execution_done_) {
            *execution_done_ = false;
            return true;
        }
        else return false;
    }

    void ArmResultCb(const GoalHandleEJP::WrappedResult &result) const {
        switch (result.code) {
            case rclcpp_action::ResultCode::SUCCEEDED:
                RCLCPP_INFO(this->get_logger(), "Arm SUCCESS");
                *execution_done_ = true;
                break;
            case rclcpp_action::ResultCode::ABORTED:
                std::cout << "Arm ABORTED" << std::endl;
                *execution_done_ = false;
                return;
            case rclcpp_action::ResultCode::CANCELED:
                std::cout << "Arm CANCELED" << std::endl;
                *execution_done_ = false;
                return;
            default:
                *execution_done_ = false;
                return;
        }
    }

private:
    std::string name_space_;
    std::shared_ptr<rclcpp::Rate> loop_rate_;
    rclcpp_action::Client<EJP>::SharedPtr arm_client_ptr_;
    std::shared_ptr<rclcpp_action::Client<EJP>::SendGoalOptions> options_;
    std::shared_ptr<bool> execution_done_;
    std::shared_ptr<bool> continue_;
    rclcpp::Subscription<WrenchStamped>::SharedPtr wrench_stamped_subscriber_;
};

void readParametersFromYAML(const std::string &filename, const std::string &name_space, double &mass, Eigen::Vector3d &com_position,
                            Eigen::VectorXd &sensor_bias, Eigen::Vector3d &sensor_pos_to_flange,
                            double &sensor_angleZ_to_flange, size_t &freq, size_t &window_size) {
    YAML::Node config = YAML::LoadFile(filename);

    std::vector<double> com_position_temp;
    std::vector<double> sensor_bias_temp;
    std::vector<double> sensor_pos_to_flange_temp;

    YAML::Node arm_parameters = config[name_space]["control_interface"]["ros__parameters"];

    mass = arm_parameters["gripper_mass"].as<double>();

    com_position_temp = arm_parameters["gripper_com"].as<std::vector<double>>();
    com_position << com_position_temp[0], com_position_temp[1], com_position_temp[2];

    sensor_bias_temp = arm_parameters["sensor_bias"].as<std::vector<double>>();
    sensor_bias << sensor_bias_temp[0], sensor_bias_temp[1], sensor_bias_temp[2],
    sensor_bias_temp[3], sensor_bias_temp[4], sensor_bias_temp[5];

    sensor_pos_to_flange_temp = arm_parameters["sensor_pos_to_flange"].as<std::vector<double>>();
    sensor_pos_to_flange << sensor_pos_to_flange_temp[0], sensor_pos_to_flange_temp[1], sensor_pos_to_flange_temp[2];

    sensor_angleZ_to_flange = arm_parameters["sensor_angleZ_to_flange"].as<double>();

    freq = arm_parameters["freq"].as<size_t>();

    window_size = arm_parameters["window_size"].as<size_t>();

    // print the parameters
    std::cout << "Mass: " << mass << std::endl;
    std::cout << "COM Position: [" << com_position[0] << ", " << com_position[1] << ", " << com_position[2] << "]" << std::endl;
    std::cout << "Sensor Bias: ["
              << sensor_bias[0] << ", " << sensor_bias[1] << ", " << sensor_bias[2] << ", "
              << sensor_bias[3] << ", " << sensor_bias[4] << ", " << sensor_bias[5] << "]"
              << std::endl;
    std::cout << "sensor pos to flange: ["
          << sensor_pos_to_flange[0] << ", " << sensor_pos_to_flange[1] << ", " << sensor_pos_to_flange[2] << "]"
          << std::endl;
    std::cout << "sensor angleZ to flange: " << sensor_angleZ_to_flange << std::endl;
    std::cout << "freq: " << freq << std::endl;
    std::cout << "window size: " << window_size << std::endl;
}
}

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    using namespace check_gravity_compensation;

    bool is_leader_arm, is_left_arm;
    if (!find_out_arm_type(is_leader_arm) || !find_out_arm_side(is_left_arm))
    {return 0;}
    assert(is_leader_arm==true || is_leader_arm == false);
    assert(is_left_arm==true || is_left_arm == false);

    //define variables to read the sensor settings
    double mass;
    Eigen::Vector3d com_position;
    Eigen::VectorXd sensor_bias(6);
    Eigen::Vector3d sensor_pos_to_flange;
    double sensor_angleZ_yo_flange;
    size_t freq;
    size_t window_size;

    //read the settings from yaml file
    std::string config_path;
    std::string name_space;
    if (is_leader_arm && is_left_arm) {
        config_path = getPackageFilePath(
      "minder1_bringup", "/config/left_leader_gripper_params.yaml");
        name_space = "left_leader_arm";
    }
    else if (!is_leader_arm && is_left_arm) {
        config_path = getPackageFilePath(
      "minder1_bringup", "/config/left_follower_gripper_params.yaml");
        name_space = "left_arm";
    }
    else if (is_leader_arm && !is_left_arm) {
        config_path = getPackageFilePath(
      "minder1_bringup", "/config/right_leader_gripper_params.yaml");
        name_space = "right_leader_arm";
    }
    else if (!is_leader_arm && !is_left_arm) {
        config_path = getPackageFilePath(
      "minder1_bringup", "/config/right_follower_gripper_params.yaml");
        name_space = "right_arm";
    }
    else {
        std::cout << "The arm type is not clear, program stops." << std::endl;
        return 1;
    }
    std::cout<<"name_space_is "<<name_space<<std::endl;

    readParametersFromYAML(config_path,name_space,
        mass, com_position, sensor_bias,
        sensor_pos_to_flange, sensor_angleZ_yo_flange,
        freq, window_size);
    //Initialize the executor to send arm goals.
    auto executor = std::make_shared<sensor_calibration_result_checker>(name_space, mass,
        com_position, sensor_bias,
        sensor_pos_to_flange, sensor_angleZ_yo_flange,
        freq, window_size);
    std::thread spin_thread([executor] { spin(executor); });
    auto cleanup = [&] {
        spin_thread.join();
        rclcpp::shutdown();
        return 0;
    };
    // Home all
    EJP::Goal arm_goal;
    if (name_space == "left_arm" || name_space == "left_leader_arm") {
        sensor_calibration_result_checker::buildArmGoal(name_space, EJP::Goal::HOME,
                              {-0.208357, 0.069989, 0.0627844, -1.75303, 1.67074, 2.34379, -0.111267},
                              arm_goal);
    }
    else if (name_space == "right_arm" || name_space == "right_leader_arm") {
        sensor_calibration_result_checker::buildArmGoal(name_space, EJP::Goal::HOME,
                              {0.0902911, 0.11289, 0.0127022, -1.53814, -1.45772, 2.32079, 0.83413},
                              arm_goal);
    }
    else {
        std::cout << "Arm id must be left_arm or right_arm." << std::endl;
        return 1;
    }

    if (!executor->sendArmGoal(arm_goal)) {
        cleanup();
    }
    std::this_thread::sleep_for(std::chrono::seconds(2));
    if (name_space.find("left_arm") != std::string::npos || name_space.find("left_leader_arm") != std::string::npos) {
        for (const auto &joint_position : joint_positions_left) {
            sensor_calibration_result_checker::buildArmGoal(name_space, EJP::Goal::ABSOLUTE,
                                      joint_position, arm_goal);
            if (!executor->sendArmGoal(arm_goal)) {
                cleanup();
            }
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
    }
    else if (name_space.find("right_arm") != std::string::npos || name_space.find("right_leader_arm") != std::string::npos) {
        for (const auto &joint_position : joint_positions_right) {
            sensor_calibration_result_checker::buildArmGoal(name_space, EJP::Goal::ABSOLUTE,
                                      joint_position, arm_goal);
            if (!executor->sendArmGoal(arm_goal)) {
                cleanup();
            }
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
    }
    else {
        std::cout << "Arm id must be left_(leader_)arm or right_(leader_)arm." << std::endl;
        return 1;
    }

    cleanup();
    return 0;
}