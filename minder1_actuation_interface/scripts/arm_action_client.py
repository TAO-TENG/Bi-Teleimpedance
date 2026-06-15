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
# limitations under the License.

from arm_actuation_interface.action import ArmActuation

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from typing import Any

class ArmActuationActionClient(Node):

    def __init__(self):
        super().__init__('arm_action_client')
        self._action_client = ActionClient(self, ArmActuation, 'armActuation')
        self.action_feedback = Any
        self.action_result = Any


    def send_goal(self, arm_action):
        goal_msg = ArmActuation.Goal()
        goal_msg.arm_action = arm_action

        self._action_client.wait_for_server()

        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback)

        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected :(')
            return

        self.get_logger().info('Goal accepted :)')

        self._get_result_future = goal_handle.get_result_async()

        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('Result: {0}'.format(result.arm_result))
        # rclpy.shutdown()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info('Received feedback: {0}'.format(feedback.arm_acknowledge_result))

    def get_current_feedback(self):
        return self.action_feedback

    def get_current_result(self):
        return self.action_result


def main(args=None):
    rclpy.init(args=args)

    action_client = ArmActuationActionClient()

    action_client.send_goal("hihihihihihi")

    rclpy.spin(action_client)


if __name__ == '__main__':
    main()
