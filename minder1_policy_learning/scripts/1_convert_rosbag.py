#!/usr/bin/env python3
import os
import threading
from math import ceil

import rosbag2_py
import cv2
import glob
import pickle
import click
import yaml
import cv_bridge
import numpy as np
import os.path as osp

from datetime import datetime
from scipy.stats import norm

from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from mpl_tools import common, data_processing
from mpl_tools.robotics import compute_end_effector_pose, fr3_mdh_params
from mpl_tools.transform import quaternion_from_matrix, translation_from_matrix
import time
from utils.point_cloud_converter import fast_read_points
from scipy.spatial.transform import Rotation as R


class BagConverter:
    def __init__(self, db3_work_path, config_name, idx, left_close, right_close):
        self.db3_work_path = db3_work_path
        self.bridge = cv_bridge.CvBridge()

        self.config_name = config_name
        common.print_info(f"Using configs from: {self.config_name}")

        self.configs = common.load_omega_config(config_name)
        self.image_save_size = (self.configs["image_input_width"], self.configs["image_input_height"])

        self.idx = idx

        self._db3_files = []

        self._pkl_output_path = osp.join(self.db3_work_path, "pkl")

        if not osp.exists(self._pkl_output_path):
            os.makedirs(self._pkl_output_path, exist_ok=True)

        config_save_file = osp.join(self._pkl_output_path, f"{config_name}.yaml")
        if not osp.exists(config_save_file):
            common.save_omega_config(self.configs, osp.join(self._pkl_output_path, f"{config_name}.yaml"))

        self._bag_reader = None

        assert self.configs["action_type"] in ["joint", "ee_pose", "joint_wrench", "ee_pose_wrench"]
        self.suffix = self.configs["action_type"]
        self.action_max = np.array(self.configs["action_max_" + self.suffix])
        self.action_min = np.array(self.configs["action_min_" + self.suffix])

        self.high_freq_topic_ros_types = {}
        self.high_freq_topic_pkl_keys = {}
        for k, v in self.configs["high_freq_topics"].items():
            self.high_freq_topic_ros_types[k] = v[0]
            self.high_freq_topic_pkl_keys[k] = v[1]

        self.low_freq_topic_ros_types = {}
        self.low_freq_topic_pkl_keys = {}
        for k, v in self.configs["low_freq_topics"].items():
            self.low_freq_topic_ros_types[k] = v[0]
            self.low_freq_topic_pkl_keys[k] = v[1]

        self.key_frame_topic = None
        if "key_frame_topic" in self.configs:
            self.key_frame_topic = self.configs["key_frame_topic"]

        self.high_freq_topic_data = {}
        for k in self.high_freq_topic_ros_types.keys():
            self.high_freq_topic_data[k] = []

        self.low_freq_topic_data = {}
        for k in self.low_freq_topic_ros_types.keys():
            self.low_freq_topic_data[k] = []

        if left_close:
            self.left_gripper_closed_on_start = True
        else:
            self.left_gripper_closed_on_start = False

        if right_close:
            self.right_gripper_closed_on_start = True
        else:
            self.right_gripper_closed_on_start = False

        self.frame_data = {}
        self.frame_data_pkl_keys = {}
        for k in list(self.high_freq_topic_ros_types.keys()) + list(self.low_freq_topic_ros_types.keys()):
            self.frame_data[k] = None

        for k, v in self.high_freq_topic_pkl_keys.items():
            self.frame_data_pkl_keys[k] = v
        for k, v in self.low_freq_topic_pkl_keys.items():
            self.frame_data_pkl_keys[k] = v

        self._image_type = get_message("sensor_msgs/msg/Image")
        self._point_cloud_type = get_message("sensor_msgs/msg/PointCloud2")
        self._compressed_image_type = get_message("sensor_msgs/msg/CompressedImage")
        self._joint_state_type = get_message("sensor_msgs/msg/JointState")
        self._bool_state_type = get_message("std_msgs/msg/Bool")
        self._pose_stamped_type = get_message("geometry_msgs/msg/PoseStamped")
        self._wrench_stamped_type = get_message("geometry_msgs/msg/WrenchStamped")

        self._last_frame_time_stamp = None
        self._frame_count = 0

        self.observation = {}

        self.action = None

        self.average_interframe_time = [] # The average time for all rosbag
        self.interframe_time = 0 # The average time, calculated only for the current rosbag
        self.average_intra_time_value = 0

    @staticmethod
    def _read_bag(bag_path):
        bag_reader = rosbag2_py.SequentialReader()
        storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions("", "")
        bag_reader.open(storage_options, converter_options)
        return bag_reader

    @staticmethod
    def _read_meta(metadata_path):
        if not os.path.exists(metadata_path):
            raise FileNotFoundError(f"Metadata file not found: {metadata_path}")

        with open(metadata_path, "r") as f:
            metadata = yaml.safe_load(f)

        bag_info = metadata["rosbag2_bagfile_information"]
        if "topics_with_message_count" not in bag_info:
            raise ValueError("Invalid metadata file: 'topics_with_message_count' field not found.")

        topics = []
        for topic_info in bag_info["topics_with_message_count"]:
            topic_metadata = topic_info["topic_metadata"]
            topic = {
                "name": topic_metadata["name"],
                "type": topic_metadata["type"],
                "message_count": topic_info["message_count"],
                "serialization_format": topic_metadata.get("serialization_format", "unknown"),
            }
            topics.append(topic)

        return topics

    def add(self, bag_folder):
        db3_file = glob.glob(osp.join(self.db3_work_path, bag_folder, "*.db3"))[0]
        self._db3_files.append(db3_file)

    @property
    def num(self):
        return len(self._db3_files)

    def process(self):
        common.print_info(f"Converter {self.idx} start processing")
        file_num = len(self._db3_files)

        for i, db3_file in enumerate(self._db3_files):
            self._bag_reader = self._read_bag(db3_file)

            meta_file = osp.join(osp.dirname(db3_file), "metadata.yaml")
            if not self._check_all_topics_available(meta_file):
                common.print_error(f"Not all topics available in {db3_file}")
                continue

            common.print_info(f"Start processing {i+1}/{file_num}: {osp.basename(db3_file)}")
            self._last_frame_time_stamp = None

            key_frame_timestamp = 0
            low_frequency_initialized = False
            while self._bag_reader.has_next():
                topic, data, t = self._bag_reader.read_next()

                if not low_frequency_initialized:
                    # Fill low frequency topic data with default values
                    for k in self.low_freq_topic_data.keys():
                        if "left" in k and "right" not in k:
                            if self.left_gripper_closed_on_start:
                                self.low_freq_topic_data[k] = [0.0, t]
                            else:
                                self.low_freq_topic_data[k] = [1.0, t]  # 1.0 == gripper open
                        elif "right" in k and "left" not in k:
                            if self.right_gripper_closed_on_start:
                                self.low_freq_topic_data[k] = [0.0, t]
                            else:
                                self.low_freq_topic_data[k] = [1.0, t]
                        else:
                            raise KeyError(f"Both left and right in key {k} is not supported")
                    low_frequency_initialized = True

                if topic in self.high_freq_topic_ros_types.keys():
                    if self.high_freq_topic_data[topic] and t == self.high_freq_topic_data[topic][-1]:
                        raise ValueError("Newly got topic data's timestamp should not be the same as the previous one")
                    self.high_freq_topic_data[topic] = [data, t]
                elif topic in self.low_freq_topic_ros_types.keys():
                    self.low_freq_topic_data[topic] = [data, t]
                elif topic == self.key_frame_topic:
                    if key_frame_timestamp == 0:
                        #Currently we get only the first, ignore further key frame timestamps
                        key_frame_timestamp = t

                if self._check_all_topics_received():
                    self._pack_to_frame_data()
                    self._save_frame(osp.basename(db3_file).split(".")[0])
                    self._reset_high_frequency()
                    self._frame_count += 1

            # For the calculation of average interframe time for all rosbags
            self.average_interframe_time.append(self.interframe_time)
            self.interframe_time = 0

            # Add 'task completion indicator' to all saved frames
            self._add_completion_indicator(key_frame_timestamp * 1e-9, osp.basename(db3_file).split(".")[0])

            # Clear all existing records in both high and low freq temps after finishing reading a bag
            self._reset_high_frequency()
            self._reset_low_frequency()

            self._frame_count = 0
            common.print_info(f"Processing {osp.basename(db3_file)} finished")

        assert len(self.average_interframe_time)
        self.average_intra_time_value = sum(self.average_interframe_time) / len(self.average_interframe_time)
        common.print_info(f"Converter {self.idx} finished processing")

    def _check_all_topics_available(self, meta_file):
        topics = self._read_meta(meta_file)

        unavailable_keys = []
        for k in self.frame_data.keys():
            matched = False
            for t in topics:
                if t["name"] == k:
                    matched = True
            if not matched:
                common.print_warning(f"{k} has no match")
                if common.expect_yes_no_input(f"Is ok to proceed without {k}?"):
                    unavailable_keys.append(k)
                    continue
                return False

        # Do this after the former for loop to avoid RuntimeError: dictionary changed size during iteration
        for k in unavailable_keys:
            self._remove_unavailable_key(k)
        return True

    def _remove_unavailable_key(self, k):
        del self.frame_data[k]
        del self.frame_data_pkl_keys[k]
        if k in self.high_freq_topic_data:
            del self.high_freq_topic_data[k]
        if k in self.low_freq_topic_data:
            del self.low_freq_topic_data[k]

    def _check_all_topics_received(self):
        for k, v in self.high_freq_topic_data.items():
            if len(v) == 0:
                return False

        for k, v in self.low_freq_topic_data.items():
            if not v:
                return False
        return True

    def _pack_to_frame_data(self):
        """Get topic data and pack them into frame data.

        :return:
        """
        average_time_stamp = 0.0
        time_stamp_list = []

        for k, v in self.high_freq_topic_data.items():
            data_type = self.high_freq_topic_ros_types[k]
            data = v[0]
            timestamp = v[1]
            average_time_stamp += timestamp
            time_stamp_list.append(timestamp * 1e-9)

            if data_type == "CompressedImage":
                image = self._convert_bag_data_to_color_image(data)
                resized_image = cv2.resize(image, self.image_save_size, interpolation=cv2.INTER_LINEAR)
                if self.idx == 0:
                    cv2.imshow(f"{self.idx}_{k}", resized_image)
                    cv2.waitKey(1)
                self.frame_data[k] = resized_image
            elif data_type == "CompressedDepthImage":
                image = self._convert_compressed_depth_image_from_bag_data(data)
                resized_image = cv2.resize(image, self.image_save_size, interpolation=cv2.INTER_LINEAR)
                depth_show = (resized_image.astype(np.float32) / resized_image.max() * 255.0).astype(np.uint8)
                if self.idx == 0:
                    cv2.imshow(f"{self.idx}_{k}", depth_show)
                    cv2.waitKey(1)
                self.frame_data[k] = resized_image
            elif data_type == "PointCloud2":
                point_cloud = self._convert_point_cloud_from_bag_data(data)
                self.frame_data[k] = point_cloud
            elif data_type == "DepthImage":
                image = self._convert_depth_image_from_bag_data(data)
                resized_image = cv2.resize(image, self.image_save_size, interpolation=cv2.INTER_LINEAR)
                self.frame_data[k] = resized_image
            elif data_type == "JointState":
                positions = self._convert_bag_data_to_joint_states(data)
                self.frame_data[k] = positions
            elif data_type == "PoseStamped":
                pose = self._convert_bag_data_to_pose(data)
                self.frame_data[k] = pose
            elif data_type == "WrenchStamped":
                wrench = self._convert_bag_data_to_wrench(data)
                self.frame_data[k] = wrench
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

        self.display_gripper_states()

        # assert self._check_fk(
        #     self.frame_data["/left_arm/control_interface/joint_states"],
        #     self.frame_data["/left_arm/control_interface/pose"],
        # )
        # assert self._check_fk(
        #     self.frame_data["/right_arm/control_interface/joint_states"],
        #     self.frame_data["/right_arm/control_interface/pose"],
        # )

        average_time_stamp /= len(self.high_freq_topic_data)
        time_stamp_array = np.array(time_stamp_list)
        max_time_stamp_distance = time_stamp_array.max() - time_stamp_array.min()
        if self._last_frame_time_stamp is not None:
            delta = (average_time_stamp - self._last_frame_time_stamp) * 1e-9
            common.print_info_in_place(
                "Average intra-frame delta_t: {:.3f} | Max inner-frame delta_t: {:.3f}".format(
                    delta, max_time_stamp_distance
                )
            )
            self.interframe_time = (self.interframe_time * (self._frame_count -1) + delta) / self._frame_count
        self._last_frame_time_stamp = average_time_stamp

    @staticmethod
    def _check_fk(q, x):
        x_fk_mat = compute_end_effector_pose(q, fr3_mdh_params)
        x_fk_q = quaternion_from_matrix(x_fk_mat)
        x_fk_t = translation_from_matrix(x_fk_mat)
        return common.check_values_all_close(x_fk_t, x[:3], 0.01) and common.check_values_all_close(x_fk_q, x[3:], 0.01)

    def _convert_bag_data_to_color_image(self, data):
        msg = deserialize_message(data, self._compressed_image_type)
        np_arr = np.frombuffer(msg.data, np.uint8)
        return cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

    def _convert_depth_image_from_bag_data(self, data):
        msg = deserialize_message(data, self._image_type)
        return self.bridge.imgmsg_to_cv2(msg)

    def _convert_compressed_depth_image_from_bag_data(self, data):
        """Convert compressed depth msg to np.uint16 array. The depth values in mm.

        :param data:
        :return: uint16 type depth image
        """
        msg = deserialize_message(data, self._compressed_image_type)
        np_arr = np.frombuffer(msg.data, dtype=np.uint8)

        # https://github.com/ros-perception/image_transport_plugins/blob/rolling/compressed_depth_image_transport/src/codec.cpp#L90
        # Why 12: config_header contains 3 4-bits: the first is int type compressing format, where:
        #   UNDEFINED = -1,
        #   JPEG = 0,
        #   PNG = 1,
        #   TIFF = 2,
        # the other 2 4-bits are floats, which represent depthQuantA and depthQuantB
        # CONFIG_HEADER IS NOT USED WHEN MSG.FORMAT CONTAINS 16uc1
        # config_header = np_arr[:12]
        return cv2.imdecode(np_arr[12:], cv2.IMREAD_UNCHANGED)

    def _convert_point_cloud_from_bag_data(self, data):
        t0 = time.time()
        msg = deserialize_message(data, self._point_cloud_type)
        t1 = time.time()
        point_list = fast_read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        point_array = np.array(point_list, dtype=np.float32)
        t2 = time.time()
        # voxel_indices = np.floor(point_array / 0.005).astype(np.int32)
        # unique_voxels, indices = np.unique(voxel_indices, axis=0, return_index=True)
        # downsampled_points = point_array[indices]
        indices = np.random.choice(len(point_array), 24576, replace=False)
        downsampled_points = point_array[indices]
        t3 = time.time()
        down_xyz = np.asarray(downsampled_points)
        t4 = time.time()
        # common.print_info(
        #     "Deserialize: {:.4f} | Read point and convert: {:.4f} | Downsample: {:.4f} | as array: {:.4f} \n".format(
        #         (t1 - t0), (t2 - t1), (t3 - t2), (t4 - t3)
        #     )
        # )
        return down_xyz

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

    # 6-d rotation representation
    def _convert_bag_data_to_pose(self, data):
        msg = deserialize_message(data, self._pose_stamped_type)
        q = np.array(
            [
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ]
        )
        # Normalization
        q = data_processing.standardize_quaternion_q(q)
        q = q / np.linalg.norm(q)
        r_mat = R.from_quat(q).as_matrix()[:, :2].flatten()
        return np.array(
            [
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
                r_mat[0],
                r_mat[1],
                r_mat[2],
                r_mat[3],
                r_mat[4],
                r_mat[5]
            ]
        )

    def _convert_bag_data_to_wrench(self, data):
        msg = deserialize_message(data, self._wrench_stamped_type)
        return np.array(
            [
                msg.wrench.force.x,
                msg.wrench.force.y,
                msg.wrench.force.z,
                msg.wrench.torque.x,
                msg.wrench.torque.y,
                msg.wrench.torque.z,
            ]
        )

    def _print_time_stamp(self, time_stamp):
        if isinstance(time_stamp, int):
            print(f"Frame {self._frame_count}: ", time_stamp * 1e-9)
        else:
            print(f"Frame {self._frame_count}: ", time_stamp.sec + time_stamp.nanosec * 1e-9)

    def _save_frame(self, folder):
        if not osp.exists(osp.join(self._pkl_output_path, folder)):
            os.makedirs(osp.join(self._pkl_output_path, folder), exist_ok=True)

        if self._frame_count > 0:
            frame_id = (
                datetime.fromtimestamp(self._last_frame_time_stamp * 1e-9)
                .isoformat()
                .replace(":", "-")
                .replace(".", "-")
            )
            frame_file = osp.join(self._pkl_output_path, folder, f"{frame_id}.pkl")

            frame_dict = self.observation  # the last frame's observation
            self._update_action()
            frame_dict["control"] = self.action  # the current frame's action

            out_of_range = (self.action > self.action_max[:-1]) | (self.action < self.action_min[:-1])

            out_of_range_indices = np.where(out_of_range)[0]

            if out_of_range_indices.size > 0:
                common.print_warning(f"Action out of range detected for {frame_id}: ", out_of_range_indices)
                common.print_warning("Out of range values: ", self.action[out_of_range_indices])

            with open(frame_file, "wb") as f:
                pickle.dump(frame_dict, f)

            self._update_observation()  # update the observation with the current frame
        else:
            self._update_observation()

    def _add_completion_indicator(self, key_frame_timestamp, episode_folder):
        """Add task completeness values for frames in an episode.

        :param key_frame_timestamp: The timestamp of the most significant frame in an episode that indicates the
                                    success of a demo. We allow it to be 0, which means the demo did not success.
        :param episode_folder: Name of the folder containing ros bag's db3 file for an episode.
        :return: None
        """
        assert osp.exists(osp.join(self._pkl_output_path, episode_folder))
        pkl_files = sorted(glob.glob(osp.join(self._pkl_output_path, episode_folder, "*.pkl")))
        common.print_info(f"Adding completion indicator for {len(pkl_files)} files")
        if key_frame_timestamp == 0:
            for file_path in pkl_files:
                with open(file_path, "rb+") as f:
                    frame_dict = pickle.load(f)
                    frame_dict["completeness"] = -1.0
                    f.seek(0)
                    pickle.dump(frame_dict, f)
                    f.truncate()
            return

        # Generate indicator array with CDF of the normal distribution
        start_timestamp_str = osp.basename(pkl_files[0].split(".")[0])
        end_timestamp_str = osp.basename(pkl_files[-1].split(".")[0])
        start_timestamp = self._timestamp_str_to_timestamp(start_timestamp_str)
        end_timestamp = self._timestamp_str_to_timestamp(end_timestamp_str)

        assert start_timestamp <= key_frame_timestamp <= end_timestamp
        mu = float(key_frame_timestamp - start_timestamp) / (end_timestamp - start_timestamp)

        for file_path in pkl_files:
            timestamp_str = osp.basename(file_path.split(".")[0])
            timestamp = self._timestamp_str_to_timestamp(timestamp_str)
            x = float(timestamp - start_timestamp) / (end_timestamp - start_timestamp)
            cdf = self._calculate_completeness_as_cdf(x, mu)
            with open(file_path, "rb+") as f:
                frame_dict = pickle.load(f)
                frame_dict["completeness"] = cdf
                f.seek(0)
                pickle.dump(frame_dict, f)
                f.truncate()

    @staticmethod
    def _timestamp_str_to_timestamp(timestamp_str):
        timestamp_str = timestamp_str.replace("T", " ").replace("-", ":", 2)
        dt = datetime.strptime(timestamp_str, "%Y:%m:%d %H-%M-%S-%f")
        return dt.timestamp()

    @staticmethod
    def _calculate_completeness_as_cdf(x, mu, sigma=0.1):
        """Return the task completeness indicator in range [-1, 1]

        :param x: Value in [0, 1]
        :param mu: Key frame value in [0, 1]
        :param sigma: Standard deviation of the chosen normal distribution
        :return:
        """
        if x < 0 or x > 1:
            raise ValueError("x must inside [0, 1]")
        return norm.cdf(x, loc=mu, scale=sigma) * 2.0 - 1.0

    def _update_observation(self):
        for key_name in self.configs["cameras_sequence"]:
            for k, v in self.frame_data_pkl_keys.items():
                if v == key_name:
                    self.observation[key_name] = self.frame_data[k]
                    break
        if "point_clouds_sequence" in self.configs:
            for key_name in self.configs["point_clouds_sequence"]:
                for k, v in self.frame_data_pkl_keys.items():
                    if v == key_name:
                        self.observation[key_name] = self.frame_data[k]
                        break

        self.observation["joint_positions"] = self._concat_joint_positions()
        self.observation["ee_poses"] = self._concat_ee_poses()
        self.observation["ee_wrenches"] = self._concat_ee_wrenches()

    def _update_action(self):
        action_list = []
        for key_name in self.configs["action_sequence_" + self.suffix]:
            for k, v in self.frame_data_pkl_keys.items():
                if v == key_name:
                    action_list.append(self.frame_data[k])
                    break
        self.action = np.concatenate(action_list)


    def _concat_joint_positions(self):
        joint_positions_list = []
        for key_name in self.configs["joint_positions_sequence"]:
            for k, v in self.frame_data_pkl_keys.items():
                if v == key_name:
                    joint_positions_list.append(self.frame_data[k])
                    break

        return np.concatenate(joint_positions_list)

    def _concat_ee_poses(self):
        ee_pose_list = []
        for key_name in self.configs["ee_poses_sequence"]:
            for k, v in self.frame_data_pkl_keys.items():
                if v == key_name:
                    ee_pose_list.append(self.frame_data[k])
                    break

        return np.concatenate(ee_pose_list)

    def _concat_ee_wrenches(self):
        ee_wrench_list = []
        for key_name in self.configs["ee_wrenches_sequence"]:
            for (
                k,
                v,
            ) in self.frame_data_pkl_keys.items():
                if v == key_name:
                    ee_wrench_list.append(self.frame_data[k])
                    break
        return np.concatenate(ee_wrench_list)

    def _reset_high_frequency(self):
        for k in self.high_freq_topic_data.keys():
            self.high_freq_topic_data[k] = []

    def _reset_low_frequency(self):
        for k in self.low_freq_topic_data.keys():
            self.low_freq_topic_data[k] = []

    def display_gripper_states(self):
        image = np.zeros((self.image_save_size[1], self.image_save_size[0], 3), dtype=np.uint8)
        red = (75, 73, 227)  # BGR for red
        green = (189, 243, 106)  # BGR for green

        keys = list(self.low_freq_topic_data.keys())
        if "left" in self.config_name or "right" in self.config_name:
            color = green if self.frame_data[keys[0]][0] != 0 else red
            image[:, :] = color
        else:
            left_color = green if self.frame_data[keys[0]][0] != 0 else red
            right_color = green if self.frame_data[keys[1]][0] != 0 else red

            middle = self.image_save_size[0] // 2
            image[:, :middle] = left_color
            image[:, middle:] = right_color

        if self.idx == 0:
            cv2.imshow(f"{self.idx}_gripper state", image)
            cv2.waitKey(1)

    def get_average_interframe_time(self):
        return self.average_intra_time_value


@click.command()
@click.argument("db3_dir", type=str)
@click.argument("config_name", type=str)
@click.option(
    "--left_close", "-lc", is_flag=True, default=False, help="Set this flag if left gripper is closed on start."
)
@click.option(
    "--right_close", "-rc", is_flag=True, default=False, help="Set this flag if right gripper is closed on start."
)
def main(db3_dir, config_name, left_close, right_close):
    print("++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++")
    print(
        "The program will search for all ROS bag db3 files in ~/db3_dir path, read all files in order, \n"
        "and convert them to pkl files. ~/<db3_dir>/pkl will be used as the storage path for the pkl files."
    )
    print("++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++")

    db3_work_path = osp.join(os.environ.get("HOME"), db3_dir)

    if not osp.exists(db3_work_path):
        raise FileNotFoundError(f"{db3_work_path} does not exist")

    bag_folders = os.listdir(db3_work_path)
    for folder_name in bag_folders:
        if "rosbag2" not in folder_name:
            bag_folders.remove(folder_name)

    bag_folders_num = len(bag_folders)
    common.print_info(f"Total bag folder number: {bag_folders_num}")

    converter_list = []

    batch_size = ceil(bag_folders_num // os.cpu_count())
    batch_size = 1 if batch_size == 0 else batch_size
    common.print_info(f"Using batch size {batch_size}")

    node = None
    for i in range(len(bag_folders)):
        if i % batch_size == 0:
            node = BagConverter(db3_work_path, config_name, i // batch_size, left_close, right_close)
            converter_list.append(node)
            common.print_info(f"Added converter {i // batch_size}, total: {len(converter_list)}")

        node.add(bag_folders[i])

    total_num = 0
    for i, converter in enumerate(converter_list):
        common.print_info(f"Converter {i} has {converter.num} folders")
        total_num += converter.num
    assert bag_folders_num == total_num, common.print_error(f"Bag num {bag_folders_num} mismatch {total_num}")

    threads = []
    for converter in converter_list:
        thread = threading.Thread(target=converter.process)
        threads.append(thread)
        thread.start()

    for thread in threads:
        thread.join()

    # Calculation and saving for average interframe time
    interframe_time = []
    for converter in converter_list:
        interframe_time.append(converter.get_average_interframe_time())
    pkl_output_path = osp.join(db3_work_path, "pkl")
    configs = common.load_omega_config(config_name)
    configs["average_interframe_time"] = sum(interframe_time) / len(interframe_time)
    if not osp.exists(pkl_output_path):
        os.makedirs(pkl_output_path, exist_ok=True)
    config_save_file = osp.join(pkl_output_path, f"{config_name}.yaml")
    common.save_omega_config(configs, config_save_file)

    common.print_info("All processing done.")


if __name__ == "__main__":
    main()
