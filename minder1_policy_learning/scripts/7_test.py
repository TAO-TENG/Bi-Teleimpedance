#!/usr/bin/env python3
import glob
import os
import pickle

import rclpy
import cv2

import numpy as np
import os.path as osp

from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, JointState

from minder1_ros.minder1_policy_learning.agents.dp_agent import BimanualDPAgent


class ModelInterface:
    def __init__(self, model_work_dir):
        ckpt_path = osp.join(model_work_dir, '_dp_model', 'last.ckpt')
        if not osp.exists(ckpt_path):
            raise FileNotFoundError

        self._dp_model = BimanualDPAgent(ckpt_path=ckpt_path)

    def get_action(self, observation):
        assert isinstance(observation, dict)
        assert isinstance(observation['joint_positions'], np.ndarray)
        assert observation['joint_positions'].size == 16
        return self._dp_model.act(observation)


class TestInterface(Node):
    def __init__(self, model_work_dir, pkl_work_dir):
        super().__init__('minder1_policy_learning_test_interface')

        print(pkl_work_dir)
        if not osp.exists(pkl_work_dir):
            raise FileNotFoundError

        self._pkl_work_dir = pkl_work_dir

        self._joint_state_publishers = []

        self._image_topics = {
            '/left_arm/camera_1/camera/image_raw/compressed': CompressedImage,
            '/right_arm/camera_1/camera/image_raw/compressed': CompressedImage,
            '/gemini_336l_1/color/image_raw/compressed': CompressedImage,
        }

        self._image_observations = {
            '/left_arm/camera_1/camera/image_raw/compressed': None,
            '/right_arm/camera_1/camera/image_raw/compressed': None,
            '/gemini_336l_1/color/image_raw/compressed': None,
        }

        self._joint_state_topics = {
            '/left_arm/control_interface/joint_states': JointState,
            '/left_arm/franka_gripper_interface/joint_states': JointState,
            '/right_arm/control_interface/joint_states': JointState,
            '/right_arm/franka_gripper_interface/joint_states': JointState,
        }

        self._joint_state_observations = {
            '/left_arm/control_interface/joint_states': None,
            '/left_arm/franka_gripper_interface/joint_states': None,
            '/right_arm/control_interface/joint_states': None,
            '/right_arm/franka_gripper_interface/joint_states': None,
        }

        self._joint_command_topics = {
            '/left_arm/control_interface/joint_commands': JointState,
            '/left_arm/franka_gripper_interface/joint_commands': JointState,
            '/right_arm/control_interface/joint_commands': JointState,
            '/right_arm/franka_gripper_interface/joint_commands': JointState,
        }

        self._full_joint_state_observations = None

        self._model_interface = ModelInterface(model_work_dir)

        for k, v in self._joint_command_topics.items():
            publisher = self.create_publisher(
                v, k, 10
            )
            self._joint_state_publishers.append(publisher)

    def _publish_action(self, action):
        left_arm_action = list(map(float, action[:7]))
        left_gripper_action = action[7]
        right_arm_action = list(map(float, action[8:15]))
        right_gripper_action = action[15]

        stamp = self.get_clock().now().to_msg()
        self._publish_arm_action('left', self._joint_state_publishers[0], left_arm_action, stamp)
        self._publish_arm_action('right', self._joint_state_publishers[2], right_arm_action, stamp)

    @staticmethod
    def _publish_arm_action(arm_id, publisher, action, stamp):
        arm_cmd_msg = JointState()
        arm_cmd_msg.header.stamp = stamp
        arm_cmd_msg.name = [
            f'{arm_id}_arm_joint1',
            f'{arm_id}_arm_joint2',
            f'{arm_id}_arm_joint3',
            f'{arm_id}_arm_joint4',
            f'{arm_id}_arm_joint5',
            f'{arm_id}_arm_joint6',
            f'{arm_id}_arm_joint7'
        ]
        arm_cmd_msg.position = action
        arm_cmd_msg.velocity = [0.] * len(arm_cmd_msg.name)
        arm_cmd_msg.effort = [0.] * len(arm_cmd_msg.name)
        publisher.publish(arm_cmd_msg)

    def check_observation_available(self):
        for k, v in self._image_observations.items():
            if v is None:
                self.get_logger().info(f'{k} is not ready')
                return False

        for k, v in self._joint_state_observations.items():
            if v is None:
                self.get_logger().info(f'{k} is not ready')
                return False

        return True

    def get_observation(self):
        joint_state_values = list(self._joint_state_observations.values())
        self._full_joint_state_observations = np.concatenate([
            joint_state_values[0],
            [joint_state_values[1][0]],
            joint_state_values[2],
            [joint_state_values[3][0]]]
        )

        image_values = list(self._image_observations.values())
        observation = {'joint_positions': self._full_joint_state_observations,
                       'ee_pos_quat': [],
                       'first_camera': image_values[0],
                       'second_camera': image_values[1],
                       'third_camera': image_values[2],
                       'gripper_position': []}
        return observation

    @staticmethod
    def _load_observations(pkl_file):
        with open(pkl_file, "rb") as f:
            data = pickle.load(f)
            return data

    def run(self):
        frames = sorted(glob.glob(osp.join(self._pkl_work_dir, "*.pkl")))

        all_error = np.zeros(16)
        last_action = np.zeros(16)
        for i, frame in enumerate(frames):
            observations = self._load_observations(frame)

            new_obs = observations['joint_positions']

            if not np.all(last_action) == 0:
                all_error += np.abs(new_obs - last_action)
            print("=== Recorded observation ", i, observations['joint_positions'])

            observations['ee_pos_quat'] = []
            observations['first_camera'] = observations['third_camera']
            observations['second_camera'] = observations['third_camera']

            cv2.imshow("2", observations['second_camera'])
            cv2.waitKey(10)
            action = self._model_interface.get_action(observations)
            last_action = action
            print("--- Action given observa ", i, action)

        print(np.sum(all_error))


def main(args=None):
    rclpy.init(args=args)
    model_work_dir = osp.join(os.environ.get("HOME"), 'dp_model')
    pkl_work_dir = osp.join(os.environ.get("HOME"), 'rosbag/pkl', 'test')
    # pkl_work_dir = osp.join(os.environ.get("HOME"), 'rosbag/pkl', 'rosbag2_2024_11_15-17_56_09_0')

    test_interface = TestInterface(model_work_dir, pkl_work_dir)

    test_interface.run()

    test_interface.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
