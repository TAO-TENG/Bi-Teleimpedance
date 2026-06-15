#!/usr/bin/env python3
# Copyright 2019 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.import time

import time

from arm_actuation_interface.action import ArmActuation

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from typing import Any

from minder1_policy_learning.robot_interface_r1 import RobotInterface
from minder1_policy_learning.inference_predefined_r1 import ROSBagInterface

from rclpy.executors import MultiThreadedExecutor

class ArmActuationActionServer(Node):

    def __init__(self):
        super().__init__('arm_action_server')
        self._action_server = ActionServer(
            self,
            ArmActuation,
            'armActuation',
            self.execute_callback)

        self.arm_action_completed = False
        self.arm_action_in_progress = False
        self.arm_executor = Any
        self.rosbag_interface = Any
        self.robot_interface = Any

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing goal...')

        print("goal_handle.request.arm_action = " + str(goal_handle.request.arm_action))

        print("handling action...")


        feedback_msg = ArmActuation.Feedback()
        feedback_msg.arm_acknowledge_result = ["in progress"]
        goal_handle.publish_feedback(feedback_msg)

        # time.sleep(1)
        print("setting up arm movement details...")
        self.setup_step_details("move_paired_arms", Any)

        print("executing arm movement...")
        self.move_arms("aaa")

        goal_handle.succeed()
        print("completed action...")

        result = ArmActuation.Result()
        result.arm_result = ["completed"]
        return result


        # feedback_msg = ArmActuation.Feedback()
        # feedback_msg.partial_sequence = [0, 1]
        #
        # for i in range(1, goal_handle.request.order):
        #     feedback_msg.partial_sequence.append(
        #         feedback_msg.partial_sequence[i] + feedback_msg.partial_sequence[i-1])
        #     self.get_logger().info('Feedback: {0}'.format(feedback_msg.partial_sequence))
        #     goal_handle.publish_feedback(feedback_msg)
        #     time.sleep(1)
        #
        # goal_handle.succeed()
        #
        # result = ArmActuation.Result()
        # result.sequence = feedback_msg.partial_sequence
        # return result


    def setup_step_details(self, step_type, task_inference_object):

        if step_type == "move_paired_arms":

            if (task_inference_object == Any):
                bag_work_dir = "/home/jf/ros2_sota/src/minder1_policy_learning/config/bags/task01"

            self.arm_executor = MultiThreadedExecutor()

            #bag_work_dir = task_inference_object.current_step_details["rosbag_dir"]
            self.rosbag_interface = ROSBagInterface(bag_work_dir, self.arm_executor)
            self.robot_interface = RobotInterface("shared", self.rosbag_interface, timestep=0.01, require_obs=False)

            self.arm_executor.add_node(self.robot_interface)


    def move_arms(self, arm_name):

        if self.robot_interface.all_completed:
            print("all_completed observed from step_executor = True")
            self.arm_action_completed = True
            self.arm_action_in_progress = False
            try:
                self.robot_interface.destroy_node()
                self.robot_interface = Any
                self.rosbag_interface = Any
                shutdown_result = self.arm_executor.shutdown(timeout_sec=0)
                print("shutdown_result = " + str(shutdown_result))
            except Exception as e:
                print(e)
        else:
            self.arm_action_in_progress = True
            self.arm_executor.spin()

        print("move arm completed")

def main(args=None):
    rclpy.init(args=args)

    print("hi from arm_action_server.py !")

    arm_actuation_action_server = ArmActuationActionServer()

    try:
        rclpy.spin(arm_actuation_action_server)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
