#!/usr/bin/env python3
import os
import glob
import click

import rclpy
import rosbag2_py
from rclpy.executors import MultiThreadedExecutor
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

import numpy as np
import os.path as osp

from minder1_policy_learning.robot_interface import RobotInterface

from mpl_tools import common


class ROSBagInterface:
    def __init__(self, config_name, left_close, right_close):
        self.configs = common.load_omega_config(config_name)

        bag_work_dir = osp.join(os.environ.get("HOME"), "openmind_rosbag")
        bag_file_paths = sorted(glob.glob(osp.join(bag_work_dir, "*", "*.db3")))
        assert len(bag_file_paths) > 0

        self.bag_readers = []

        self.frame_data = {}

        self.high_freq_topic_ros_types = {}
        for k, v in self.configs["high_freq_topics"].items():
            if v[0] != "JointState":
                continue
            self.high_freq_topic_ros_types[k] = v[0]

        self.low_freq_topic_ros_types = {}
        for k, v in self.configs["low_freq_topics"].items():
            self.low_freq_topic_ros_types[k] = v[0]

        self.high_freq_topic_data = {}
        for k in self.high_freq_topic_ros_types.keys():
            self.high_freq_topic_data[k] = []

        self.low_freq_topic_data = {}
        for k in self.low_freq_topic_ros_types.keys():
            if "left" in k and "right" not in k:
                if left_close:
                    self.low_freq_topic_data[k] = [0.0, 0]
                else:
                    self.low_freq_topic_data[k] = [1.0, 0]  # 1.0 == gripper open
            elif "right" in k and "left" not in k:
                if right_close:
                    self.low_freq_topic_data[k] = [0.0, 0]
                else:
                    self.low_freq_topic_data[k] = [1.0, 0]
            else:
                raise KeyError(f"Both left and right in key {k} is not supported")

        for bag_file_path in bag_file_paths:
            self.bag_readers.append(self.read_bag(bag_file_path))
            if len(self.bag_readers) == 1:
                break

        self.bag_num = len(self.bag_readers)
        common.print_info(f"Multi-model interface Loaded {self.bag_num} models")

        self._joint_state_type = get_message("sensor_msgs/msg/JointState")
        self._bool_state_type = get_message("std_msgs/msg/Bool")

        self.last_t = None
        self.current_model_id = -1

    @staticmethod
    def read_bag(bag_path):
        bag_reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions("", "")
        bag_reader.open(storage_options, converter_options)
        return bag_reader

    def check_all_topics_received(self):
        for k, v in self.high_freq_topic_data.items():
            if len(v) == 0:
                return False

        for k, v in self.low_freq_topic_data.items():
            if not v:
                return False
        return True

    def _convert_bag_data_to_joint_states(self, data):
        msg = deserialize_message(data, self._joint_state_type)
        positions = np.array(msg.position)
        # velocities = np.array(msg.velocity)
        return positions

    def _convert_gripper_state(self, data):
        if isinstance(data, float):
            return data
        else:
            msg = deserialize_message(data, self._bool_state_type)
            if msg.data:
                # Close
                return 0.0
            else:
                # Open
                return 1.0

    def pack_to_frame_data(self):
        """Get topic data and pack them into frame data.

        :return:
        """
        for k, v in self.high_freq_topic_data.items():
            data_type = self.high_freq_topic_ros_types[k]
            data = v[0]

            if data_type == "JointState":
                positions = self._convert_bag_data_to_joint_states(data)
                self.frame_data[k] = positions
            else:
                raise NotImplementedError

        for k, v in self.low_freq_topic_data.items():
            data_type = self.low_freq_topic_ros_types[k]
            data = v[0]
            if data_type == "Bool":
                state_value = self._convert_gripper_state(data)
                # CAUTION dzp Only get the first value for gripper as the two values are the same
                self.frame_data[k] = [state_value]
            else:
                raise NotImplementedError

        action = np.hstack(
            (
                self.frame_data["/left_arm/control_interface/joint_states"],
                self.frame_data["/left_arm/franka_gripper_interface/state"],
                self.frame_data["/right_arm/control_interface/joint_states"],
                self.frame_data["/right_arm/franka_gripper_interface/state"],
            )
        )
        return action

    def reset_high_frequency(self):
        for k in self.high_freq_topic_data.keys():
            self.high_freq_topic_data[k] = []

    def get_action(self, observation):
        frame_data = None
        all_complete = True

        while self.bag_readers[0].has_next():
            topic, data, t = self.bag_readers[0].read_next()

            if self.last_t is not None and t < self.last_t:
                continue

            if topic in self.high_freq_topic_ros_types.keys():
                self.high_freq_topic_data[topic] = [data, t]
                common.print_warning(f"high {t}")

            if topic in self.low_freq_topic_ros_types.keys():
                self.low_freq_topic_data[topic] = [data, t]

            if self.check_all_topics_received():
                all_complete = False
                self.last_t = t
                frame_data = self.pack_to_frame_data()
                self.reset_high_frequency()
                break

        if all_complete:
            self.last_t = None

        return frame_data, all_complete, 1


@click.command()
@click.option("--config_name", "-c", default="dp", type=str, help="Model specific config file's name.")
@click.option(
    "--left_close", "-lc", is_flag=True, default=False, help="Set this flag if left gripper is closed on start."
)
@click.option(
    "--right_close", "-rc", is_flag=True, default=False, help="Set this flag if right gripper is closed on start."
)
def main(config_name, left_close, right_close):
    rclpy.init(args=None)

    # If num_threads is not given, all threads the cpu can provide will be used
    executor = MultiThreadedExecutor()

    rosbag_interface = ROSBagInterface(config_name, left_close, right_close)
    robot_interface = RobotInterface(
        config_name, rosbag_interface, left_close=left_close, right_close=right_close, timestep=0.01, require_obs=False
    )
    executor.add_node(robot_interface)
    executor.add_node(robot_interface.franka_arm_interface)
    executor.add_node(robot_interface.franka_hand_interface)

    executor.spin()

    robot_interface.franka_hand_interface.destroy_node()
    robot_interface.franka_arm_interface.destroy_node()
    robot_interface.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
