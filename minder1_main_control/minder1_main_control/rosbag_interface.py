#!/usr/bin/env python3
import glob
import os
import yaml

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

import numpy as np
import os.path as osp

from mpl_tools import common, robotics, transform


class ConditionedReader:
    def __init__(self, bag_reader, end_time):
        self._reader = bag_reader
        self._is_used = False
        self._end_time = end_time
        self._omit_last_nano_sec = 0

    def has_next(self):
        return self._reader.has_next()

    def read_next(self):
        return self._reader.read_next()

    def set_used(self):
        self._is_used = True

    @property
    def used(self):
        return self._is_used

    @property
    def padded_end_time(self):
        return self._end_time - self._omit_last_nano_sec

    @property
    def omit_last_nano_sec(self):
        return self._omit_last_nano_sec

    @omit_last_nano_sec.setter
    def omit_last_nano_sec(self, nano_sec):
        self._omit_last_nano_sec = nano_sec


class MultiBagInterface:
    def __init__(self, arm_id, logger):
        self.shared_configs = common.load_omega_config("shared")
        self._logger = logger

        self.arm_id = arm_id
        self.configs = common.load_omega_config(f"dp_{arm_id}")

        self._reverse_topic_keys = common.create_reverse_mapping(self.configs["topic_keys"])

        if self.arm_id == "left" or self.arm_id == "dual":
            self._left_arm_joint_state_key = self._reverse_topic_keys["joint_positions_1"]
            self._left_gripper_state_key = self._reverse_topic_keys["joint_positions_2"]

        if self.arm_id == "right" or self.arm_id == "dual":
            self._right_arm_joint_state_key = self._reverse_topic_keys["joint_positions_3"]
            self._right_gripper_state_key = self._reverse_topic_keys["joint_positions_4"]

        self.bag_work_path = osp.expanduser(
            osp.join(str(self.shared_configs["workspace"]), self.shared_configs["bag_dir_name"])
        )
        assert osp.exists(self.bag_work_path), common.print_error(f"No bag work path {self.bag_work_path}")

        self._bag_readers = {}
        self._load_all_bags()
        self._current_bag_reader = None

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
            self.low_freq_topic_data[k] = []

        self._joint_state_type = get_message("sensor_msgs/msg/JointState")
        self._bool_state_type = get_message("std_msgs/msg/Bool")

        self._previous_desired_action = None
        self._last_t = None

    def _load_all_bags(self):
        bag_dirs = os.listdir(self.bag_work_path)

        for bag_dir in bag_dirs:
            if self.arm_id not in bag_dir:
                continue

            self._load_one_bag(bag_dir)

        self._bag_num = len(self._bag_readers)
        self._logger.info(f"Bag interface loaded {self._bag_num} bags for {self.arm_id} arm")

    def _load_one_bag(self, bag_dir):
        db3_path = glob.glob(osp.join(self.bag_work_path, bag_dir, "*.db3"))
        assert len(db3_path) == 1
        db3_path = db3_path[0]

        meta_path = glob.glob(osp.join(self.bag_work_path, bag_dir, "*.yaml"))
        assert len(meta_path) == 1
        meta_path = meta_path[0]
        self._bag_readers[bag_dir] = ConditionedReader(self._read_bag(db3_path), self._read_meta(meta_path))

    def _reload_current_bag(self, bag_dir):
        self._load_one_bag(bag_dir)
        self._current_bag_reader = self._bag_readers[bag_dir]
        assert self._current_bag_reader.has_next()

    def _reload_bag(self, bag_dir_name):
        self._load_one_bag(bag_dir_name)
        assert self._bag_readers[bag_dir_name].has_next()

    @staticmethod
    def _read_bag(bag_path):
        bag_reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions("", "")
        bag_reader.open(storage_options, converter_options)
        return bag_reader

    @staticmethod
    def _read_meta(metadata_path):
        if not osp.exists(metadata_path):
            raise FileNotFoundError(f"Metadata file not found: {metadata_path}")

        with open(metadata_path, "r") as f:
            metadata = yaml.safe_load(f)

        bag_info = metadata["rosbag2_bagfile_information"]
        if "starting_time" not in bag_info:
            raise ValueError("Invalid metadata file: 'starting_time' field not found.")

        starting_time = bag_info["starting_time"]["nanoseconds_since_epoch"]
        duration = bag_info["duration"]["nanoseconds"]

        end_time = starting_time + duration
        return end_time

    def _set_gripper_initial_state(self, left_gripper_closed, right_gripper_closed):
        for k in self.low_freq_topic_ros_types.keys():
            if "gripper" not in k:
                common.print_warning("The word 'gripper' should be in the key")
                continue

            if "left" in k and "right" not in k:
                if left_gripper_closed:
                    self.low_freq_topic_data[k] = [0.0, 0]
                else:
                    self.low_freq_topic_data[k] = [1.0, 0]  # 1.0 == gripper open
            elif "right" in k and "left" not in k:
                if right_gripper_closed:
                    self.low_freq_topic_data[k] = [0.0, 0]
                else:
                    self.low_freq_topic_data[k] = [1.0, 0]
            else:
                raise KeyError(f"Both left and right in key {k} is not supported")

    def _check_all_topics_received(self):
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

    def _pack_to_frame_data(self):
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

        if self.arm_id == "left":
            action = np.hstack(
                (
                    self.frame_data[self._left_arm_joint_state_key],
                    self.frame_data[self._left_gripper_state_key],
                )
            )
        elif self.arm_id == "right":
            action = np.hstack(
                (
                    self.frame_data[self._right_arm_joint_state_key],
                    self.frame_data[self._right_gripper_state_key],
                )
            )
        else:
            action = np.hstack(
                (
                    self.frame_data[self._left_arm_joint_state_key],
                    self.frame_data[self._left_gripper_state_key],
                    self.frame_data[self._right_arm_joint_state_key],
                    self.frame_data[self._right_gripper_state_key],
                )
            )

        return action

    def _reset_high_frequency(self):
        for k in self.high_freq_topic_data.keys():
            self.high_freq_topic_data[k] = []

    def _validate_bag_name(self, name):
        if name not in self._bag_readers.keys():
            self._logger.error(f"⛔ Bag dir name '{name}' does not exist")
            nearest = common.find_nearest_string(name, self._bag_readers.keys())
            if nearest is not None:
                self._logger.warning(f"Do you mean '{nearest}'?")
            return False
        return True

    def select_bag(
        self, arm_id, bag_dir_name, left_gripper_closed, right_gripper_closed, current_pose, omit_last_nano_sec=0
    ):
        self._set_gripper_initial_state(left_gripper_closed, right_gripper_closed)

        if isinstance(bag_dir_name, list):
            self._logger.info("🧲 Multiple bag defined, choose the most adjacent one ...")

            selected_idx = -1
            min_distance = float("inf")
            for i, name in enumerate(bag_dir_name):
                if not self._validate_bag_name(name):
                    continue

                first_action, _ = self._get_first_action(name, left_gripper_closed, right_gripper_closed)
                # Calculate only arm q and do not consider gripper
                if arm_id == "left" or arm_id == "right":
                    assert len(current_pose) == 7
                    assert len(first_action) == 8
                    x_mat = robotics.compute_end_effector_pose(first_action[:7], robotics.fr3_mdh_params)
                    # x_q = transform.quaternion_from_matrix(x_mat)
                    x_t = transform.translation_from_matrix(x_mat)
                    distance = np.linalg.norm(current_pose[:3] - x_t)
                else:
                    assert len(current_pose) == 14
                    assert len(first_action) == 16
                    x_mat_l = robotics.compute_end_effector_pose(first_action[:7], robotics.fr3_mdh_params)
                    x_mat_r = robotics.compute_end_effector_pose(first_action[8:15], robotics.fr3_mdh_params)
                    x_t_l = transform.translation_from_matrix(x_mat_l)
                    x_t_r = transform.translation_from_matrix(x_mat_r)
                    distance = np.linalg.norm(current_pose[:3] - x_t_l) + np.linalg.norm(current_pose[7:10] - x_t_r)

                if distance < min_distance:
                    min_distance = distance
                    selected_idx = i

            if selected_idx < 0:
                return False

            self._logger.info(f"✅ Most adjacent bag '{bag_dir_name[selected_idx]}' | distance: {min_distance}")
            self._current_bag_reader = self._bag_readers[bag_dir_name[selected_idx]]
        else:
            if not self._validate_bag_name(bag_dir_name):
                return False

            self._current_bag_reader = self._bag_readers[bag_dir_name]

        self._current_bag_reader.omit_last_nano_sec = omit_last_nano_sec

        if self._current_bag_reader.used:
            self._reload_current_bag(bag_dir_name)

        return True

    def get_action(self, previous_actual_action=None):
        if self._current_bag_reader is None:
            raise ValueError("Current bag reader should not be none when using get_action")

        action, t = self._get_next_action_after_timestamp(self._last_t)

        if action is None:
            self.stop()
            return None, True

        if t > self._current_bag_reader.padded_end_time:
            self.stop()
            common.print_warning("Bag early stop due to exceeding padded end time")
            return None, True

        if previous_actual_action is None:
            if self._previous_desired_action is None:
                self._previous_desired_action = action
            self._last_t = t
            return action, False
        else:
            if common.check_values_all_close(previous_actual_action, self._previous_desired_action, 1e-3):
                self._previous_desired_action = action
                self._last_t = t
                return action, False
            else:
                return self._previous_desired_action, False

    def _get_next_action_after_timestamp(self, timestamp):
        while self._current_bag_reader.has_next():
            topic, data, t = self._current_bag_reader.read_next()

            if timestamp is not None and t < timestamp:
                continue

            if topic in self.high_freq_topic_ros_types.keys():
                self.high_freq_topic_data[topic] = [data, t]
            if topic in self.low_freq_topic_ros_types.keys():
                self.low_freq_topic_data[topic] = [data, t]

            if self._check_all_topics_received():
                action = self._pack_to_frame_data()
                self._reset_high_frequency()
                return action, t

        return None, None

    def _get_first_action(self, bag_dir_name, left_gripper_closed, right_gripper_closed):
        self._reload_bag(bag_dir_name)
        self._set_gripper_initial_state(left_gripper_closed, right_gripper_closed)
        while self._bag_readers[bag_dir_name].has_next():
            topic, data, t = self._bag_readers[bag_dir_name].read_next()

            if topic in self.high_freq_topic_ros_types.keys():
                self.high_freq_topic_data[topic] = [data, t]
            if topic in self.low_freq_topic_ros_types.keys():
                self.low_freq_topic_data[topic] = [data, t]

            if self._check_all_topics_received():
                action = self._pack_to_frame_data()
                self._reset_high_frequency()
                return np.array(action), t

        raise ValueError(f"Not getting first action from '{bag_dir_name}' is unexpected")

    def stop(self):
        self._previous_desired_action = None
        self._last_t = None
        self._current_bag_reader.set_used()
