#!/usr/bin/env python3

import os
import rclpy
import signal
from rclpy.executors import MultiThreadedExecutor

from pydub import AudioSegment
from pydub.playback import play

from minder1_main_control.llm_interface import LLMInterface
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy

from std_msgs.msg import String, Int32
from sensor_msgs.msg import JointState
from minder1_msgs.msg import MissionState

from minder1_main_control.mission_interface import CongeeMissionContext

from mpl_tools import common


class LLMMissionInterpreter(Node):
    def __init__(self):
        super().__init__("llm_mission_interpreter")

        self.yaml_config = {}
        llm_yaml_file = os.path.expanduser("~/openmind/minder1_ros/minder1_main_control/config/llm.yaml")
        self.load_llm_yaml(llm_yaml_file)

        self._mission_context = CongeeMissionContext(self.get_logger())

        self.llm_transcriber = LLMInterface(self.yaml_config, self.get_logger())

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

        self._update_group = MutuallyExclusiveCallbackGroup()

        self._congee_cooked_time_sub = self.create_subscription(
            Int32, "/congee_cooked_time", self._update_cooked_time_cb, 10, callback_group=self._update_group
        )

        self._served_times_sub = self.create_subscription(
            Int32, "/served_times", self._update_served_times_cb, 10, callback_group=self._update_group
        )

        self._mission_state_sub = self.create_subscription(
            MissionState, "/mission_state", self._update_mission_state_cb, 10, callback_group=self._update_group
        )

        self._process_group = MutuallyExclusiveCallbackGroup()
        self._timer = self.create_timer(0.1, self._process_cb, callback_group=self._process_group)

        self.mission_control_pub = self.create_publisher(String, "/llm/mission_control", 10)

        self.get_logger().info("🟢 LLM mission interpreter ready")

        mp3_path = os.path.join(os.path.dirname(__file__), "../resource/online.mp3")
        song = AudioSegment.from_mp3(mp3_path)
        play(song)

    def load_llm_yaml(self, llm_file):
        if not os.path.exists(llm_file):
            raise FileNotFoundError(f"{llm_file} does not exist")

        new_dict = common.load_yaml(llm_file)
        self.yaml_config = self.yaml_config | new_dict

    def _left_state_cb(self, msg):
        try:
            width = msg.position[0] * 2
            left_gripper_holding_object = bool((0.08 - width) > 8e-3)
            self._mission_context.set_left_gripper_holding_object(left_gripper_holding_object)
        except IndexError as e:
            self.get_logger().warning(f"Left gripper state callback raised {e}")

    def _right_state_cb(self, msg):
        try:
            width = msg.position[0] * 2
            right_gripper_holding_object = bool((0.08 - width) > 8e-3)
            self._mission_context.set_right_gripper_holding_object(right_gripper_holding_object)
        except IndexError as e:
            self.get_logger().warning(f"Right gripper state callback raised {e}")

    def _update_cooked_time_cb(self, msg):
        if msg.data != self._mission_context.get_congee_cooked_time_in_minutes():
            self._mission_context.set_congee_cooked_time_in_minutes(msg.data)
            self.get_logger().info(f"⏳ Congee cooked duration updated to: {msg.data} min")

    def _update_served_times_cb(self, msg):
        if msg.data != self._mission_context.get_served_times():
            self._mission_context.set_served_times(msg.data)
            self.get_logger().info(f"🥣 Served times update to: {msg.data}")

    def _update_mission_state_cb(self, msg):
        if msg.state == MissionState.IN_EXECUTION:
            self._mission_context.current_mission = msg.mission
        else:
            if msg.state == MissionState.FINISHED:
                if msg.mission != self._mission_context.current_mission:
                    self.get_logger().warning(
                        f"Finished mission {msg.mission} unexpectedly not be '{self._mission_context.current_mission}'"
                    )
                on_finish_action = self._mission_context.try_fetch_on_finish_action()
                if on_finish_action is not None:
                    self.llm_transcriber.llm_answer_generator.play_predefined_audio(on_finish_action, "zh")
            # This should be called after try_fetch_on_finish_action
            self._mission_context.current_mission = ""

    def _process_cb(self):
        mission_cmd = self.llm_transcriber.llm_content_generation(self._mission_context)

        if mission_cmd is None:
            return

        mission_msg = String()
        mission_msg.data = mission_cmd
        self.mission_control_pub.publish(mission_msg)
        self.get_logger().info(f"Published mission command '{mission_cmd}'")


def main():
    try:
        rclpy.init(args=None)

        llm_mission_interpreter = LLMMissionInterpreter()

        executor = MultiThreadedExecutor()
        executor.add_node(llm_mission_interpreter)

        def signal_handler(sig, frame):
            rclpy.shutdown()

        signal.signal(signal.SIGINT, signal_handler)
        signal.signal(signal.SIGTERM, signal_handler)

        try:
            executor.spin()
        except Exception as e:
            print(f"Exception during spin: {e}")

    except Exception as e:
        print(f"Error occurred: {e}")


if __name__ == "__main__":
    main()
