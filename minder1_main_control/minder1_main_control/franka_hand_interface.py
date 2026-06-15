import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, HistoryPolicy

from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from franka_msgs.action import Grasp, Move


class FrankaGripperInterface(Node):
    def __init__(self):
        super().__init__("minder1_franka_gripper_interface")
        self._gripper_state_threshold = 0.5

        self.gripper_grasp_action_clients = {}
        self.gripper_move_action_clients = {}

        self.gripper_grasp_actions = {
            "/left_arm/franka_gripper_interface/grasp": Grasp,
            "/right_arm/franka_gripper_interface/grasp": Grasp,
        }

        self.gripper_move_actions = {
            "/left_arm/franka_gripper_interface/move": Move,
            "/right_arm/franka_gripper_interface/move": Move,
        }

        self._is_left_gripper_open = True
        self._is_right_gripper_open = True

        gripper_state_cb_group = MutuallyExclusiveCallbackGroup()
        gripper_state_cb_qos_profile = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5)
        self._left_state_sub = self.create_subscription(
            JointState,
            "/left_arm/franka_gripper_interface/joint_states",
            self._left_state_cb,
            qos_profile=gripper_state_cb_qos_profile,
            callback_group=gripper_state_cb_group,
        )
        self._right_state_sub = self.create_subscription(
            JointState,
            "/right_arm/franka_gripper_interface/joint_states",
            self._right_state_cb,
            qos_profile=gripper_state_cb_qos_profile,
            callback_group=gripper_state_cb_group,
        )

        self._left_gripper_finished = True
        self._right_gripper_finished = True

        self._callback_groups = {}
        for k in {*self.gripper_move_actions.keys(), *self.gripper_grasp_actions.keys()}:
            self._callback_groups[k] = MutuallyExclusiveCallbackGroup()

        for k, v in self.gripper_grasp_actions.items():
            client = ActionClient(self, v, k, callback_group=self._callback_groups[k])
            if "left" in k and "right" not in k:
                self.gripper_grasp_action_clients["left"] = client
            elif "right" in k and "left" not in k:
                self.gripper_grasp_action_clients["right"] = client
            else:
                raise KeyError(f"Ambiguous key for gripper grasp action client: {k}")

        for k, v in self.gripper_move_actions.items():
            client = ActionClient(self, v, k, callback_group=self._callback_groups[k])
            if "left" in k and "right" not in k:
                self.gripper_move_action_clients["left"] = client
            elif "right" in k and "left" not in k:
                self.gripper_move_action_clients["right"] = client
            else:
                raise KeyError(f"Ambiguous key for gripper move action client: {k}")

    def _left_state_cb(self, msg):
        try:
            width = msg.position[0] * 2
            self._is_left_gripper_open = abs(width - 0.08) < 1e-2
        except IndexError as e:
            self.get_logger().warning(f"Left gripper state callback raised {e}")

    def _right_state_cb(self, msg):
        try:
            width = msg.position[0] * 2
            self._is_right_gripper_open = abs(width - 0.08) < 1e-2
        except IndexError as e:
            self.get_logger().warning(f"Right gripper state callback raised {e}")

    def set_gripper_initial_state(self, is_left_closed, is_right_closed):
        self.set_left_gripper_initial_state(is_left_closed)
        self.set_right_gripper_initial_state(is_right_closed)

    def set_left_gripper_initial_state(self, is_left_closed):
        if is_left_closed and self._is_left_gripper_open:
            self.close_left_gripper()
        if not is_left_closed and not self._is_left_gripper_open:
            self.open_left_gripper()

    def set_right_gripper_initial_state(self, is_right_closed):
        if is_right_closed and self._is_right_gripper_open:
            self.close_right_gripper()
        if not is_right_closed and not self._is_right_gripper_open:
            self.open_right_gripper()

    def open_left_gripper(self):
        self.get_logger().info("🔵 Left gripper reset started")
        self._left_gripper_finished = False

        self._call_left_gripper_action_client("open")
        self._wait_for_left_gripper_action_finish()

        self._is_left_gripper_open = True
        self.get_logger().info("🔵 Left gripper reset finished")

    def close_left_gripper(self):
        self.get_logger().info("🔵 Left gripper closing ...")
        self._left_gripper_finished = False

        self._call_left_gripper_action_client("close")
        self._wait_for_left_gripper_action_finish()

        self._is_left_gripper_open = False
        self.get_logger().info("🔵 Left gripper closed")

    def open_right_gripper(self):
        self.get_logger().info("🔵 Right gripper reset started")
        self._right_gripper_finished = False

        self._call_right_gripper_action_client("open")
        self._wait_for_right_gripper_action_finish()

        self._is_right_gripper_open = True
        self.get_logger().info("🔵 Right gripper reset finished")

    def close_right_gripper(self):
        self.get_logger().info("🔵 Right gripper closing ...")
        self._right_gripper_finished = False

        self._call_right_gripper_action_client("close")
        self._wait_for_right_gripper_action_finish()

        self._is_right_gripper_open = False
        self.get_logger().info("🔵 Right gripper closed")

    def open_grippers(self):
        self.get_logger().info("🔵 On reset grippers")
        self._left_gripper_finished = False
        self._right_gripper_finished = False

        self._call_left_gripper_action_client("open")
        self._call_right_gripper_action_client("open")
        self._wait_for_both_grippers_action_finish()

        self._is_left_gripper_open = True
        self._is_right_gripper_open = True
        self.get_logger().info("🔵 Grippers reset")

    def close_grippers(self):
        self.get_logger().info("🔵 On close grippers")
        self._left_gripper_finished = False
        self._right_gripper_finished = False

        self._call_left_gripper_action_client("close")
        self._call_right_gripper_action_client("close")
        self._wait_for_both_grippers_action_finish()

        self._is_left_gripper_open = True
        self._is_right_gripper_open = True
        self.get_logger().info("🔵 Grippers closed")

    def send_left_gripper_goal(self, gripper_action):
        if self._is_left_gripper_open and gripper_action < self._gripper_state_threshold:
            self._left_gripper_finished = False
            self._call_left_gripper_action_client("close")
            self._wait_for_left_gripper_action_finish()
            self._is_left_gripper_open = False

        if not self._is_left_gripper_open and gripper_action >= self._gripper_state_threshold:
            self._left_gripper_finished = False
            self._call_left_gripper_action_client("open")
            self._wait_for_left_gripper_action_finish()
            self._is_left_gripper_open = True

    def send_right_gripper_goal(self, gripper_action):
        if self._is_right_gripper_open and gripper_action < self._gripper_state_threshold:
            self._right_gripper_finished = False
            self._call_right_gripper_action_client("close")
            self._wait_for_right_gripper_action_finish()
            self._is_right_gripper_open = False

        if not self._is_right_gripper_open and gripper_action >= self._gripper_state_threshold:
            self._right_gripper_finished = False
            self._call_right_gripper_action_client("open")
            self._wait_for_right_gripper_action_finish()
            self._is_right_gripper_open = True

    def send_left_gripper_goal_no_wait(self, gripper_action):
        if self._is_left_gripper_open and gripper_action < self._gripper_state_threshold:
            self._call_left_gripper_action_client("close")
            self._is_left_gripper_open = False

        if not self._is_left_gripper_open and gripper_action >= self._gripper_state_threshold:
            self._call_left_gripper_action_client("open")
            self._is_left_gripper_open = True

    def send_right_gripper_goal_no_wait(self, gripper_action):
        if self._is_right_gripper_open and gripper_action < self._gripper_state_threshold:
            self._call_right_gripper_action_client("close")
            self._is_right_gripper_open = False

        if not self._is_right_gripper_open and gripper_action >= self._gripper_state_threshold:
            self._call_right_gripper_action_client("open")
            self._is_right_gripper_open = True

    def _wait_for_left_gripper_action_finish(self, timeout=5):
        start_time = time.time()

        while rclpy.ok():
            if self._left_gripper_finished:
                break

            if time.time() - start_time > timeout:
                self.get_logger().warning("Timeout occurred while waiting for left gripper action to finish.")
                self._left_gripper_finished = True
                break

            time.sleep(0.01)

    def _wait_for_right_gripper_action_finish(self, timeout=5):
        start_time = time.time()

        while rclpy.ok():
            if self._right_gripper_finished:
                break

            if time.time() - start_time > timeout:
                self.get_logger().warning("Timeout occurred while waiting for right gripper action to finish.")
                self._right_gripper_finished = True
                break

            time.sleep(0.01)

    def _wait_for_both_grippers_action_finish(self, timeout=5):
        start_time = time.time()

        while rclpy.ok():
            if self._left_gripper_finished and self._right_gripper_finished:
                break

            if time.time() - start_time > timeout:
                self.get_logger().warning("Timeout occurred while waiting for both grippers action to finish.")
                self._left_gripper_finished = True
                self._right_gripper_finished = True
                break

            time.sleep(0.01)

    def _call_left_gripper_action_client(self, control_str):
        assert control_str in ["open", "close"]
        goal_msg = Grasp.Goal()
        if control_str == "open":
            goal_msg.width = 0.08
            goal_msg.force = 10.0
        else:
            goal_msg.width = 0.0
            goal_msg.force = 40.0

        goal_msg.speed = 0.5
        goal_msg.epsilon.inner = 0.08
        goal_msg.epsilon.outer = 0.08

        self.gripper_grasp_action_clients["left"].wait_for_server()
        self.left_gripper_send_goal_future = self.gripper_grasp_action_clients["left"].send_goal_async(goal_msg)
        self.left_gripper_send_goal_future.add_done_callback(
            lambda f: self._left_gripper_goal_response_callback(f, control_str)
        )

    def _call_right_gripper_action_client(self, control_str):
        assert control_str in ["open", "close"]
        goal_msg = Grasp.Goal()
        if control_str == "open":
            goal_msg.width = 0.08
            goal_msg.force = 10.0
        else:
            goal_msg.width = 0.0
            goal_msg.force = 40.0

        goal_msg.speed = 0.5
        goal_msg.epsilon.inner = 0.08
        goal_msg.epsilon.outer = 0.08

        self.gripper_grasp_action_clients["right"].wait_for_server()
        self.right_gripper_send_goal_future = self.gripper_grasp_action_clients["right"].send_goal_async(goal_msg)
        self.right_gripper_send_goal_future.add_done_callback(
            lambda f: self._right_gripper_goal_response_callback(f, control_str)
        )

    def _left_gripper_goal_response_callback(self, future, control_str):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for left gripper {control_str} rejected")
            return

        left_gripper_get_result_future = goal_handle.get_result_async()
        left_gripper_get_result_future.add_done_callback(
            lambda f: self._gripper_get_result_callback(f, "left", control_str)
        )

    def _right_gripper_goal_response_callback(self, future, control_str):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for right gripper {control_str} rejected")
            return

        right_gripper_get_result_future = goal_handle.get_result_async()
        right_gripper_get_result_future.add_done_callback(
            lambda f: self._gripper_get_result_callback(f, "right", control_str)
        )

    def _gripper_get_result_callback(self, future, gripper_id, control_str):
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"✅ '{gripper_id}' gripper '{control_str}' succeeded")
        else:
            self.get_logger().warning(f"⚠ '{gripper_id}' gripper {control_str} failed ({status})")

        if gripper_id == "left":
            if control_str == "open":
                self._is_left_gripper_open = True
            else:
                self._is_left_gripper_open = False
            self._left_gripper_finished = True
        else:
            if control_str == "open":
                self._is_right_gripper_open = True
            else:
                self._is_right_gripper_open = False
            self._right_gripper_finished = True
