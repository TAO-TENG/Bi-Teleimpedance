from minder1_actuation_interface.action import ArmActuation

from rclpy.action import ActionClient
from rclpy.node import Node

from typing import Any
from action_msgs.msg import GoalStatus

from mpl_tools import common


class TaskActionClient(Node):
    def __init__(self, arm_id):
        super().__init__(f"task_action_client_{arm_id}")

        common.assert_value_in_list(arm_id, ["left", "right", "dual"])
        self.arm_id = arm_id

        self.action_feedback = Any
        self.action_result = Any
        self._goal_handle = Any

        self._step = None

        self._action_client = ActionClient(self, ArmActuation, f"{self.arm_id}_arm_task_actuation")

        self.get_logger().info(f"🟢 Task action client for {self.arm_id} arm initialized")

    def send_goal(self, step):
        assert step.state != "finished" and step.state != "failed"
        self._step = step

        self.get_logger().info(f"{self.get_name()} is sending goal for {self._step.step_id} ...")
        goal_msg = ArmActuation.Goal()

        goal_msg.task_file = step.full_path
        goal_msg.delay = float(step.time_from_previous)

        if not self._action_client.wait_for_server(timeout_sec=5):
            raise TimeoutError(f"{self.get_name()} cannot connect to the server")

        self._send_goal_future = self._action_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)
        self.get_logger().info(f"{self.get_name()} goal sent for {self._step.step_id}")

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.get_logger().info(f"Received feedback for: {feedback.arm_acknowledge_result}")
        self.action_feedback = feedback.arm_acknowledge_result

    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().info("Goal rejected")
            self._step.state = "failed"
            return

        self._goal_handle = goal_handle
        self._step.state = "in_execution"

        self.get_logger().info(f"Goal {self._pretty_uuid()} accepted")

        self._get_result_future = self._goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._step.state = "finished"
        else:
            self._step.state = "failed"

        result = future.result().result.arm_result
        self.get_logger().info(f"Result for goal {self._pretty_uuid()}: {result}")

    def get_goal_handle_id(self):
        return self._goal_handle.goal_id.uuid

    def get_current_feedback(self):
        return self.action_feedback

    def cancel_goal(self):
        if self._goal_handle:
            self.get_logger().info("Cancelling goal...")
            cancel_future = self._goal_handle.cancel_goal_async()
            cancel_future.add_done_callback(self._cancel_done_callback)
        else:
            self.get_logger().error("No active goal to cancel.")

    def _cancel_done_callback(self, future):
        cancel_response = future.result()
        if len(cancel_response.goals_canceling) > 0:
            self.get_logger().info("Goal successfully canceled")
        else:
            self.get_logger().info("Goal failed to cancel")

    def _pretty_uuid(self):
        uuid = self._goal_handle.goal_id.uuid
        return "-".join([str(i) for i in uuid[:4]])
