import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from std_msgs.msg import Empty, Bool
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from minder1_msgs.action import ExecuteJointPositions, ExecuteJointWaypoints


class FrankaArmsInterface(Node):
    def __init__(self):
        super().__init__("minder1_franka_arms_interface")

        self.absolute_reset_action = list(map(float, [0, -0.7854, 0, -2.3562, 0, 1.5708, 0.7854]))
        self.relative_reset_action = list(map(float, [0, -0.05, 0, 0, 0, 0, 0]))

        self._arm_joint_state_publishers = {}
        self._execute_joint_positions_clients = {}
        self._execute_joint_waypoints_clients = {}

        self.arm_joint_command_topics = {
            "/left_arm/control_interface/joint_commands": JointState,
            "/right_arm/control_interface/joint_commands": JointState,
        }

        self.arm_execute_joint_positions_actions = {
            "/left_arm/control_interface/execute/joint/positions": ExecuteJointPositions,
            "/right_arm/control_interface/execute/joint/positions": ExecuteJointPositions,
        }

        self.arm_execute_joint_waypoints_actions = {
            "/left_arm/control_interface/execute/joint/waypoints": ExecuteJointWaypoints,
            "/right_arm/control_interface/execute/joint/waypoints": ExecuteJointWaypoints,
        }

        for k, v in self.arm_joint_command_topics.items():
            publisher = self.create_publisher(v, k, 10)
            if "left" in k and "right" not in k:
                self._arm_joint_state_publishers["left"] = publisher
            elif "right" in k and "left" not in k:
                self._arm_joint_state_publishers["right"] = publisher
            else:
                raise KeyError(f"Ambiguous key for arm joint commands: {k}")

        self.left_arm_ejp_send_goal_future = None
        self.right_arm_ejp_send_goal_future = None
        self.left_arm_ejw_send_goal_future = None
        self.right_arm_ejw_send_goal_future = None

        self._cancel_all_action_pub = self.create_publisher(Empty, "/cancel_arm_actions", 10)

        self._pause_resume_action_pub = self.create_publisher(Bool, "/pause_resume_arm_actions", 10)

        self._callback_groups = {}
        for k in self.arm_execute_joint_positions_actions.keys():
            self._callback_groups[k] = MutuallyExclusiveCallbackGroup()
        for k in self.arm_execute_joint_waypoints_actions.keys():
            self._callback_groups[k] = MutuallyExclusiveCallbackGroup()

        for k, v in self.arm_execute_joint_positions_actions.items():
            client = ActionClient(self, v, k, callback_group=self._callback_groups[k])
            if "left" in k and "right" not in k:
                self._execute_joint_positions_clients["left"] = client
            elif "right" in k and "left" not in k:
                self._execute_joint_positions_clients["right"] = client
            else:
                raise KeyError(f"Ambiguous key for arm_execute_joint_positions_clients: {k}")

        for k, v in self.arm_execute_joint_waypoints_actions.items():
            client = ActionClient(self, v, k, callback_group=self._callback_groups[k])
            if "left" in k and "right" not in k:
                self._execute_joint_waypoints_clients["left"] = client
            elif "right" in k and "left" not in k:
                self._execute_joint_waypoints_clients["right"] = client
            else:
                raise KeyError(f"Ambiguous key for arm_execute_joint_waypoints_clients: {k}")

        self._e_stopped = False
        self._is_paused = False

        self.left_arm_finished = True
        self.right_arm_finished = True

    def e_stop(self):
        if not self.left_arm_finished or not self.right_arm_finished:
            self._e_stopped = True
            
    def release_stop(self):
        self._e_stopped = False

    def pause(self):
        self._is_paused = True
        self._publish_pause_resume_action_msg(True)

    def resume(self):
        self._is_paused = False
        self._publish_pause_resume_action_msg(False)

    def publish_arm_action(self, arm_id, action):
        if self._e_stopped:
            return 
        
        assert arm_id in ["left", "right"]
        stamp = self.get_clock().now().to_msg()
        arm_cmd_msg = JointState()
        arm_cmd_msg.header.stamp = stamp
        arm_cmd_msg.name = [
            f"{arm_id}_arm_joint1",
            f"{arm_id}_arm_joint2",
            f"{arm_id}_arm_joint3",
            f"{arm_id}_arm_joint4",
            f"{arm_id}_arm_joint5",
            f"{arm_id}_arm_joint6",
            f"{arm_id}_arm_joint7",
        ]
        arm_cmd_msg.position = action
        arm_cmd_msg.velocity = [0.0] * len(arm_cmd_msg.name)
        arm_cmd_msg.effort = [0.0] * len(arm_cmd_msg.name)
        self._arm_joint_state_publishers[arm_id].publish(arm_cmd_msg)

    def reset_arms(self, timeout=6):
        self.get_logger().info("On reset both arms")
        self.left_arm_finished = False
        self.right_arm_finished = False

        self._call_left_arm_action_client(self.relative_reset_action, 1)
        self._call_right_arm_action_client(self.relative_reset_action, 1)
        if not self._wait_for_arms_action_finish(timeout):
            return False

        time.sleep(0.5)

        self.left_arm_finished = False
        self.right_arm_finished = False

        self._call_left_arm_action_client(self.absolute_reset_action, 0)
        self._call_right_arm_action_client(self.absolute_reset_action, 0)

        if not self._wait_for_arms_action_finish(timeout):
            return False

        self.get_logger().info("Reset both arms finished")
        return True

    def reset_left_arm(self, timeout=6):
        self.get_logger().info("On reset left arm")
        self.left_arm_finished = False

        self._call_left_arm_action_client(self.relative_reset_action, 1)
        if not self._wait_for_left_arm_action_finish(timeout):
            return False

        time.sleep(0.5)

        self.left_arm_finished = False

        self._call_left_arm_action_client(self.absolute_reset_action, 0)
        if not self._wait_for_left_arm_action_finish(timeout):
            return False

        self.get_logger().info("Reset left arm finished")
        return True

    def reset_right_arm(self, timeout=6):
        self.get_logger().info("On reset right arm")
        self.right_arm_finished = False

        self._call_right_arm_action_client(self.relative_reset_action, 1)
        if not self._wait_for_right_arm_action_finish(timeout):
            return False

        time.sleep(0.5)

        self.right_arm_finished = False

        self._call_right_arm_action_client(self.absolute_reset_action, 0)
        if not self._wait_for_right_arm_action_finish(timeout):
            return False

        self.get_logger().info("Reset right arm finished")
        return True

    def left_arm_execute_trajectory(self, goal_msg):
        self.left_arm_finished = False

        if not self._execute_joint_waypoints_clients["left"].wait_for_server(timeout_sec=3):
            raise TimeoutError("Left arm EJW action server not available")

        self.left_arm_ejw_send_goal_future = self._execute_joint_waypoints_clients["left"].send_goal_async(goal_msg)
        self.left_arm_ejw_send_goal_future.add_done_callback(lambda f: self._arm_ejw_goal_response_cb(f, "left"))

        t = goal_msg.trajectory.points[-1].time_from_start.sec
        return self._wait_for_left_arm_action_finish(t + 3)

    def right_arm_execute_trajectory(self, goal_msg):
        self.right_arm_finished = False

        if not self._execute_joint_waypoints_clients["right"].wait_for_server(timeout_sec=3):
            raise TimeoutError("Right arm EJW action server not available")

        self.right_arm_ejw_send_goal_future = self._execute_joint_waypoints_clients["right"].send_goal_async(goal_msg)
        self.right_arm_ejw_send_goal_future.add_done_callback(lambda f: self._arm_ejw_goal_response_cb(f, "right"))

        t = goal_msg.trajectory.points[-1].time_from_start.sec
        return self._wait_for_right_arm_action_finish(t + 3)

    def dual_arm_execute_trajectory(self, left_goal_msg, right_goal_msg):
        self.left_arm_finished = False
        self.right_arm_finished = False

        if not self._execute_joint_waypoints_clients["left"].wait_for_server(timeout_sec=3):
            raise TimeoutError("Left arm EJW action server not available")

        if not self._execute_joint_waypoints_clients["right"].wait_for_server(timeout_sec=3):
            raise TimeoutError("Right arm EJW action server not available")

        left_arm_ejw_send_goal_future = self._execute_joint_waypoints_clients["left"].send_goal_async(left_goal_msg)
        right_arm_ejw_send_goal_future = self._execute_joint_waypoints_clients["right"].send_goal_async(right_goal_msg)

        left_arm_ejw_send_goal_future.add_done_callback(lambda f: self._arm_ejw_goal_response_cb(f, "left"))
        right_arm_ejw_send_goal_future.add_done_callback(lambda f: self._arm_ejw_goal_response_cb(f, "right"))

        t_left = left_goal_msg.trajectory.points[-1].time_from_start.sec
        t_right = right_goal_msg.trajectory.points[-1].time_from_start.sec
        t_max = max(t_left, t_right)
        return self._wait_for_arms_action_finish(t_max + 3)

    def _call_left_arm_action_client(self, goal, goal_type):
        goal_object = ExecuteJointPositions.Goal
        assert goal_type in [goal_object.ABSOLUTE, goal_object.RELATIVE, goal_object.HOME]

        goal_msg = goal_object()
        goal_msg.goal_type = goal_type
        goal_msg.goal_positions = goal

        if not self._execute_joint_positions_clients["left"].wait_for_server(timeout_sec=3):
            raise TimeoutError("Left arm EJP action server not available")

        self.left_arm_ejp_send_goal_future = self._execute_joint_positions_clients["left"].send_goal_async(goal_msg)
        self.left_arm_ejp_send_goal_future.add_done_callback(lambda f: self._arm_ejp_goal_response_cb(f, "left"))

    def _call_right_arm_action_client(self, goal, goal_type):
        goal_object = ExecuteJointPositions.Goal
        assert goal_type in [goal_object.ABSOLUTE, goal_object.RELATIVE, goal_object.HOME]

        goal_msg = goal_object()
        goal_msg.goal_type = goal_type
        goal_msg.goal_positions = goal

        if not self._execute_joint_positions_clients["right"].wait_for_server(timeout_sec=3):
            raise TimeoutError("Right arm EJP action server not available")

        self.right_arm_ejp_send_goal_future = self._execute_joint_positions_clients["right"].send_goal_async(goal_msg)
        self.right_arm_ejp_send_goal_future.add_done_callback(lambda f: self._arm_ejp_goal_response_cb(f, "right"))

    def _arm_ejp_goal_response_cb(self, future, arm_id):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for {arm_id} arm rejected")
            return

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(lambda f: self._arm_ejp_get_result_callback(f, arm_id))

    def _arm_ejw_goal_response_cb(self, future, arm_id):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for {arm_id} arm rejected")
            return

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(lambda f: self._arm_ejw_get_result_callback(f, arm_id))

    def _arm_ejp_get_result_callback(self, future, arm_id):
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"The {arm_id} arm execute joint positions action succeeded")
        else:
            self.get_logger().warning(f"The {arm_id} arm execute joint positions action failed with status: {status}")

        if arm_id == "left":
            self.left_arm_finished = True
            self.left_arm_ejp_send_goal_future = None
        else:
            self.right_arm_finished = True
            self.right_arm_ejp_send_goal_future = None

    def _arm_ejw_get_result_callback(self, future, arm_id):
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"{arm_id} arm execute joint waypoints action succeeded")
        else:
            self.get_logger().warning(f"{arm_id} arm execute joint waypoints action failed with status: {status}")

        if arm_id == "left":
            self.left_arm_finished = True
            self.left_arm_ejw_send_goal_future = None
        else:
            self.right_arm_finished = True
            self.right_arm_ejw_send_goal_future = None

    def _wait_for_arms_action_finish(self, timeout=6):
        start_time = time.time()
        elapsed_time = 0

        while rclpy.ok():
            if self._e_stopped:
                self.left_arm_finished = True
                self.right_arm_finished = True
                self._cancel_left_arm_goal()
                self._cancel_right_arm_goal()
                self._publish_cancel_action_msg()
                self.get_logger().warning("Dual arm action terminated")
                return False

            if self.left_arm_finished and self.right_arm_finished:
                self.get_logger().info("Dual arm action completed")
                return True

            current_time = time.time()
            if not self._is_paused:
                elapsed_time += current_time - start_time

            start_time = current_time

            if elapsed_time >= timeout:
                self.get_logger().warning("Timeout while waiting for both arm action to finish")
                self.left_arm_finished = True
                self.right_arm_finished = True
                return True

            time.sleep(max(0.0, min(0.01, timeout - elapsed_time)))

    def _wait_for_left_arm_action_finish(self, timeout=6):
        start_time = time.time()
        elapsed_time = 0

        while rclpy.ok():
            if self._e_stopped:
                self.left_arm_finished = True
                self._cancel_left_arm_goal()
                self._publish_cancel_action_msg()
                self.get_logger().warning("Left arm action terminated")
                return False

            if self.left_arm_finished:
                self.get_logger().info("Left arm action completed")
                return True

            current_time = time.time()
            if not self._is_paused:
                elapsed_time += current_time - start_time

            start_time = current_time

            if elapsed_time >= timeout:
                self.get_logger().warning("Timeout while waiting for left arm action to finish")
                self.left_arm_finished = True
                return True

            time.sleep(max(0.0, min(0.01, timeout - elapsed_time)))

    def _wait_for_right_arm_action_finish(self, timeout=6):
        start_time = time.time()
        elapsed_time = 0

        while rclpy.ok():
            if self._e_stopped:
                self.right_arm_finished = True
                self._cancel_right_arm_goal()
                self._publish_cancel_action_msg()
                self.get_logger().warning("Right arm action terminated")
                return False

            if self.right_arm_finished:
                self.get_logger().info("Right arm action completed")
                return True

            current_time = time.time()
            if not self._is_paused:
                elapsed_time += current_time - start_time

            start_time = current_time

            if elapsed_time >= timeout:
                self.get_logger().warning("Timeout while waiting for right arm action to finish")
                self.right_arm_finished = True
                return True

            time.sleep(max(0.0, min(0.01, timeout - elapsed_time)))

    def _cancel_left_arm_goal(self):
        if self.left_arm_ejp_send_goal_future is not None:
            if not self.left_arm_ejp_send_goal_future.done():
                self.left_arm_ejp_send_goal_future.cancel()
                self.get_logger().warning("Left EJP Goal canceled")

            self.left_arm_ejp_send_goal_future = None

        if self.left_arm_ejw_send_goal_future is not None:
            if not self.left_arm_ejw_send_goal_future.done():
                self.left_arm_ejw_send_goal_future.cancel()
                self.get_logger().warning("Left EJW Goal canceled")

            self.left_arm_ejw_send_goal_future = None

    def _cancel_right_arm_goal(self):
        if self.right_arm_ejp_send_goal_future is not None:
            if not self.right_arm_ejp_send_goal_future.done():
                self.right_arm_ejp_send_goal_future.cancel()
                self.get_logger().warning("Right EJP goal sending canceled")

            self.right_arm_ejp_send_goal_future = None

        if self.right_arm_ejw_send_goal_future is not None:
            if not self.right_arm_ejw_send_goal_future.done():
                self.right_arm_ejw_send_goal_future.cancel()
                self.get_logger().warning("Right EJW goal sending canceled")

            self.right_arm_ejw_send_goal_future = None

    def _publish_cancel_action_msg(self):
        msg = Empty()
        self._cancel_all_action_pub.publish(msg)
        self.get_logger().info("Cancel arm action msg published")

    def _publish_pause_resume_action_msg(self, is_paused):
        msg = Bool()
        msg.data = is_paused
        self._pause_resume_action_pub.publish(msg)
        self.get_logger().info(f"Pause = {is_paused} action msg published")
