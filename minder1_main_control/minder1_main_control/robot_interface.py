import collections
import time
import cv2
import threading

import rclpy
import rclpy.qos as qos
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from cv_bridge import CvBridge

import numpy as np

from sensor_msgs.msg import CompressedImage, JointState, PointCloud2
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped, WrenchStamped
from trajectory_msgs.msg import JointTrajectoryPoint

from minder1_msgs.action import ExecuteJointWaypoints
from minder1_main_control.franka_hand_interface import FrankaGripperInterface
from minder1_main_control.franka_arm_interface import FrankaArmsInterface
from mpl_tools import common

from utils.point_cloud_converter import fast_read_points

__all__ = ["ExecutionResult", "ComposedRobotInterface"]


class ROSMsgInterface(Node):
    def __init__(self):
        super().__init__("ros_msg_interface")
        self.configs = common.load_omega_config("dp_dual")

        self.image_size = (
            self.configs["image_input_width"],
            self.configs["image_input_height"],
        )

        self._bridge = CvBridge()

        self.observation = None
        self.is_left_gripper_desired_state_set = False
        self.is_right_gripper_desired_state_set = False

        self._image_update_time = time.time()

        self._subscribers = []

        self.image_topics = {}
        self.image_topic_keys = {}
        self.image_observations = {}
        for k, v in self.configs["image_topics"].items():
            self.image_topics[k] = v
            self.image_topic_keys[k] = self.configs["topic_keys"][k]
            self.image_observations[k] = None

        self.joint_state_topics = {}
        self.joint_state_topic_keys = {}
        self.joint_state_observations = {}
        for k, v in self.configs["joint_state_topics"].items():
            self.joint_state_topics[k] = v
            self.joint_state_topic_keys[k] = self.configs["topic_keys"][k]
            self.joint_state_observations[k] = None

        self.ee_pose_topics = {}
        self.ee_pose_topic_keys = {}
        self.ee_pose_observations = {}
        for k, v in self.configs["ee_pose_topics"].items():
            self.ee_pose_topics[k] = v
            self.ee_pose_topic_keys[k] = self.configs["topic_keys"][k]
            self.ee_pose_observations[k] = None

        self.ee_wrench_topics = {}
        self.ee_wrench_topic_keys = {}
        self.ee_wrench_observations = {}
        for k, v in self.configs["ee_wrench_topics"].items():
            self.ee_wrench_topics[k] = v
            self.ee_wrench_topic_keys[k] = self.configs["topic_keys"][k]
            self.ee_wrench_observations[k] = None

        if "point_clouds_sequence" in self.configs:
            self.point_cloud_topics = {}
            self.point_cloud_topic_keys = {}
            self.point_cloud_observations = {}
            for k, v in self.configs["point_cloud_topics"].items():
                self.point_cloud_topics[k] = v
                self.point_cloud_topic_keys[k] = self.configs["topic_keys"][k]
                self.point_cloud_observations[k] = None

        self._callback_groups = {}
        for k in {
            *self.image_topics,
            *self.joint_state_topics,
            *self.ee_pose_topics,
            *self.ee_wrench_topics,
        }:
            self._callback_groups[k] = MutuallyExclusiveCallbackGroup()

        if "point_clouds_sequence" in self.configs:
            for k in self.point_cloud_topics:
                self._callback_groups[k] = MutuallyExclusiveCallbackGroup()

        qos_profile = rclpy.qos.QoSProfile(
            depth=5,
            history=qos.QoSHistoryPolicy.KEEP_LAST,
            reliability=qos.ReliabilityPolicy.RELIABLE,
        )

        for k, v in self.image_topics.items():
            if v == "CompressedImage":
                image_subscriber = self.create_subscription(
                    CompressedImage,
                    k,
                    self._create_image_callback(k),
                    qos_profile,
                    callback_group=self._callback_groups[k],
                )
            elif v == "CompressedDepthImage":
                image_subscriber = self.create_subscription(
                    CompressedImage,
                    k,
                    self._create_depth_image_callback(k),
                    qos_profile,
                    callback_group=self._callback_groups[k],
                )
            else:
                raise ValueError
            self._subscribers.append(image_subscriber)

        for k, v in self.joint_state_topics.items():
            if v == "JointState":
                v = JointState
            elif v == "Bool":
                v = Bool
            else:
                raise ValueError(f"Msg type {v} is unknown for joint state topics")
            js_subscriber = self.create_subscription(
                v,
                k,
                self._create_joint_state_callback(k),
                qos_profile,
                callback_group=self._callback_groups[k],
            )
            self._subscribers.append(js_subscriber)

        for k, v in self.ee_pose_topics.items():
            if v == "PoseStamped":
                v = PoseStamped
            else:
                raise ValueError(f"Msg type {v} is unknown for ee pose topics")
            pose_subscriber = self.create_subscription(
                v,
                k,
                self._create_ee_pose_callback(k),
                qos_profile,
                callback_group=self._callback_groups[k],
            )
            self._subscribers.append(pose_subscriber)

        for k, v in self.ee_wrench_topics.items():
            if v == "WrenchStamped":
                v = WrenchStamped
            else:
                raise ValueError
            wrench_subscriber = self.create_subscription(
                v,
                k,
                self._create_ee_wrench_callback(k),
                qos_profile,
                callback_group=self._callback_groups[k],
            )
            self._subscribers.append(wrench_subscriber)

        if "point_clouds_sequence" in self.configs:
            for k, v in self.point_cloud_topics.items():
                if v == "PointCloud2":
                    v = PointCloud2
                else:
                    raise ValueError
                point_cloud_subscriber = self.create_subscription(
                    v,
                    k,
                    self._create_point_cloud_callback(k),
                    qos_profile,
                    callback_group=self._callback_groups[k],
                )
                self._subscribers.append(point_cloud_subscriber)

    def _create_image_callback(self, topic):
        def callback(msg):
            self._image_callback(msg, topic)

        return callback

    def _create_depth_image_callback(self, topic):
        def callback(msg):
            self._depth_image_callback(msg, topic)

        return callback

    def _create_joint_state_callback(self, topic):
        def callback(msg):
            self._joint_state_callback(msg, topic)

        return callback

    def _create_ee_pose_callback(self, topic):
        def callback(msg):
            self._ee_pose_callback(msg, topic)

        return callback

    def _create_ee_wrench_callback(self, topic):
        def callback(msg):
            self._ee_wrench_callback(msg, topic)

        return callback

    def _create_point_cloud_callback(self, topic):
        def callback(msg):
            self._point_cloud_callback(msg, topic)

        return callback

    def _image_callback(self, msg, topic):
        # self.get_logger().warning(f"Image callback executed for: {topic}")
        cv_image = self._bridge.compressed_imgmsg_to_cv2(msg, desired_encoding="passthrough")
        resized_image = cv2.resize(cv_image, self.image_size, interpolation=cv2.INTER_LINEAR)
        self.image_observations[topic] = resized_image

    def _depth_image_callback(self, msg, topic):
        # elapsed_time = time.time() - self._image_update_time
        # self.get_logger().warning(f"Depth image callback hz: {1.0 / elapsed_time}")
        # self._image_update_time = time.time()

        np_arr = np.frombuffer(msg.data, dtype=np.uint8)
        depth_image = cv2.imdecode(np_arr[12:], cv2.IMREAD_UNCHANGED)
        resized_image = cv2.resize(depth_image, self.image_size, interpolation=cv2.INTER_LINEAR)
        self.image_observations[topic] = resized_image

    def _joint_state_callback(self, msg, topic):
        if "gripper" in topic:
            # CAUTION dzp special treatment for franka gripper
            assert isinstance(msg.data, bool)
            if msg.data:
                self.joint_state_observations[topic] = np.array([0.0])
            else:
                self.joint_state_observations[topic] = np.array([1.0])
        else:
            self.joint_state_observations[topic] = np.array(msg.position)

    def _ee_pose_callback(self, msg, topic):
        # msg = PoseStamped()
        self.ee_pose_observations[topic] = np.array(
            [
                msg.pose.position.x,
                msg.pose.position.y,
                msg.pose.position.z,
                msg.pose.orientation.x,
                msg.pose.orientation.y,
                msg.pose.orientation.z,
                msg.pose.orientation.w,
            ]
        )

    def _ee_wrench_callback(self, msg, topic):
        self.ee_wrench_observations[topic] = np.array(
            [
                msg.wrench.force.x,
                msg.wrench.force.y,
                msg.wrench.force.z,
                msg.wrench.torque.x,
                msg.wrench.torque.y,
                msg.wrench.torque.z,
            ]
        )

    def _point_cloud_callback(self, msg, topic):
        point_list = fast_read_points(msg, field_names=("x", "y", "z"), skip_nans=True)
        point_array = np.array(point_list, dtype=np.float32)
        indices = np.random.choice(len(point_array), 24576, replace=False)
        downsampled_points = point_array[indices]
        down_xyz = np.asarray(downsampled_points)
        self.point_cloud_observations[topic] = down_xyz

    def check_observation_available(self):
        for k, v in self.image_observations.items():
            if v is None:
                self.get_logger().info(f"{k} is not ready")
                return False

        for k, v in self.joint_state_observations.items():
            if v is None:
                self.get_logger().info(f"{k} is not ready")
                return False

        for k, v in self.ee_pose_observations.items():
            if v is None:
                self.get_logger().info(f"{k} is not ready")
                return False

        for k, v in self.ee_wrench_observations.items():
            if v is None:
                self.get_logger().info(f"{k} is not ready")
                return False

        if "point_clouds_sequence" in self.configs:
            for k, v in self.point_cloud_observations.items():
                if v is None:
                    self.get_logger().info(f"{k} is not ready")
                    return False

        return True

    def set_gripper_initial_state(self, is_left_closed, is_right_closed):
        for k, v in self.configs["joint_state_topics"].items():
            if "gripper" not in k:
                continue

            if "left" in k and "right" not in k:
                if is_left_closed:
                    self.joint_state_observations[k] = np.array([0.0])
                else:
                    self.joint_state_observations[k] = np.array([1.0])
            elif "right" in k and "left" not in k:
                if is_right_closed:
                    self.joint_state_observations[k] = np.array([0.0])
                else:
                    self.joint_state_observations[k] = np.array([1.0])
            else:
                raise KeyError("Left and right should not both exist in gripper state topic")

        self.is_left_gripper_desired_state_set = True
        self.is_right_gripper_desired_state_set = True

    def set_left_gripper_initial_state(self, is_left_closed):
        for k, v in self.configs["joint_state_topics"].items():
            if "gripper" not in k:
                continue

            if "left" in k and "right" not in k:
                if is_left_closed:
                    self.joint_state_observations[k] = np.array([0.0])
                else:
                    self.joint_state_observations[k] = np.array([1.0])

                self.is_left_gripper_desired_state_set = True

    def set_right_gripper_initial_state(self, is_right_closed):
        for k, v in self.configs["joint_state_topics"].items():
            if "gripper" not in k:
                continue

            if "left" not in k and "right" in k:
                if is_right_closed:
                    self.joint_state_observations[k] = np.array([0.0])
                else:
                    self.joint_state_observations[k] = np.array([1.0])

                self.is_right_gripper_desired_state_set = True

    def clear_image_observation(self):
        for k in self.image_observations.keys():
            self.image_observations[k] = None

    def reset_observation(self):
        for k in self.image_observations.keys():
            self.image_observations[k] = None

        for k in self.joint_state_observations.keys():
            self.joint_state_observations[k] = None

        for k in self.ee_pose_observations.keys():
            self.ee_pose_observations[k] = None

        for k in self.ee_wrench_observations.keys():
            self.ee_wrench_observations[k] = None

        if "point_clouds_sequence" in self.configs:
            for k in self.point_cloud_observations.keys():
                self.point_cloud_observations[k] = None

    def get_left_arm_observation(self):
        if not self.is_left_gripper_desired_state_set:
            self.get_logger().error("Left gripper desired state is not set")
            return None

        joint_state_values_list = []
        for m in ["joint_positions_1", "joint_positions_2"]:
            for k, v in self.joint_state_topic_keys.items():
                if m == v:
                    joint_state_values_list.append(self.joint_state_observations[k])
                    break

        joint_state_observations = np.concatenate(joint_state_values_list)

        ee_pose_values_list = []
        for k, v in self.ee_pose_topic_keys.items():
            if v == "ee_pose_1":
                ee_pose_values_list.append(self.ee_pose_observations[k])
                break

        ee_pose_observations = np.concatenate(ee_pose_values_list)

        ee_wrench_values_list = []
        for k, v in self.ee_wrench_topic_keys.items():
            if v == "ee_wrench_1":
                ee_wrench_values_list.append(self.ee_wrench_observations[k])
                break

        ee_wrench_observations = np.concatenate(ee_wrench_values_list)

        observation = {
            "joint_positions": joint_state_observations,
            "ee_poses": ee_pose_observations,
            "ee_wrenches": ee_wrench_observations,
        }

        for m in ["camera_1", "camera_3", "camera_4"]:
            for k, v in self.image_topic_keys.items():
                if m == v:
                    observation[v] = self.image_observations[k]

        if "point_clouds_sequence" in self.configs:
            for m in ["point_cloud_1"]:
                for k, v in self.point_cloud_topic_keys.items():
                    if m == v:
                        observation[v] = self.point_cloud_observations[k]

        return observation

    def get_right_arm_observation(self):
        if not self.is_right_gripper_desired_state_set:
            self.get_logger().error("Right gripper desired state is not set")
            return None

        joint_state_values_list = []
        for m in ["joint_positions_3", "joint_positions_4"]:
            for k, v in self.joint_state_topic_keys.items():
                if m == v:
                    joint_state_values_list.append(self.joint_state_observations[k])
                    break

        joint_state_observations = np.concatenate(joint_state_values_list)

        ee_pose_values_list = []
        for k, v in self.ee_pose_topic_keys.items():
            if v == "ee_pose_2":
                ee_pose_values_list.append(self.ee_pose_observations[k])
                break

        ee_pose_observations = np.concatenate(ee_pose_values_list)

        ee_wrench_values_list = []
        for k, v in self.ee_wrench_topic_keys.items():
            if v == "ee_wrench_2":
                ee_wrench_values_list.append(self.ee_wrench_observations[k])
                break

        ee_wrench_observations = np.concatenate(ee_wrench_values_list)

        observation = {
            "joint_positions": joint_state_observations,
            "ee_poses": ee_pose_observations,
            "ee_wrenches": ee_wrench_observations,
        }

        for m in ["camera_2", "camera_3", "camera_4"]:
            for k, v in self.image_topic_keys.items():
                if m == v:
                    observation[v] = self.image_observations[k]

        if "point_clouds_sequence" in self.configs:
            for m in ["point_cloud_1"]:
                for k, v in self.point_cloud_topic_keys.items():
                    if m == v:
                        observation[v] = self.point_cloud_observations[k]

        return observation

    def get_dual_arm_observation(self):
        if not self.is_left_gripper_desired_state_set or not self.is_right_gripper_desired_state_set:
            self.get_logger().error("Dual gripper desired state is not set")
            return None

        joint_state_values_list = []
        for m in self.configs["joint_positions_sequence"]:
            for k, v in self.joint_state_topic_keys.items():
                if m == v:
                    joint_state_values_list.append(self.joint_state_observations[k])
                    break

        full_joint_state_observations = np.concatenate(joint_state_values_list)

        ee_pose_values_list = []
        for m in self.configs["ee_poses_sequence"]:
            for k, v in self.ee_pose_topic_keys.items():
                if m == v:
                    ee_pose_values_list.append(self.ee_pose_observations[k])
                    break

        full_ee_pose_observations = np.concatenate(ee_pose_values_list)

        ee_wrench_values_list = []
        for m in self.configs["ee_wrenches_sequence"]:
            for k, v in self.ee_wrench_topic_keys.items():
                if m == v:
                    ee_wrench_values_list.append(self.ee_wrench_observations[k])
                    break

        full_ee_wrench_observations = np.concatenate(ee_wrench_values_list)

        observation = {
            "joint_positions": full_joint_state_observations,
            "ee_poses": full_ee_pose_observations,
            "ee_wrenches": full_ee_wrench_observations,
        }

        for m in self.configs["cameras_sequence"]:
            for k, v in self.image_topic_keys.items():
                if m == v:
                    observation[v] = self.image_observations[k]

        if "point_clouds_sequence" in self.configs:
            for m in ["point_cloud_1"]:
                for k, v in self.point_cloud_topic_keys.items():
                    if m == v:
                        observation[v] = self.point_cloud_observations[k]

        if self.configs["debug"] and self.configs["show_image"]:
            cv2.imshow("Image", observation[self.configs["camera_sequence"][0]])
            cv2.waitKey()

        return observation


class RobotStateMonitor:
    def __init__(self, timeout):
        self._timeout = timeout
        self._previous_action = None
        self._current_action = None

        self._last_updated_time = None

        self._abnormal = False

    def set_current_action(self, action):
        if action is None:
            return

        if self._previous_action is None:
            self._previous_action = action
            return

        self._current_action = action
        if common.check_values_all_close(self._previous_action, self._current_action, 1e-1):
            if self._last_updated_time is None:
                self._last_updated_time = time.time()
            else:
                if time.time() - self._last_updated_time > self._timeout:
                    self._abnormal = True
        else:
            self._last_updated_time = None
            self._abnormal = False

        self._previous_action = self._current_action

    @property
    def is_abnormal(self):
        if self._timeout <= 0:
            return False
        return self._abnormal

    @is_abnormal.setter
    def is_abnormal(self, is_abnormal):
        self._abnormal = is_abnormal


class ExecutionResult:
    def __init__(self, t="unknown"):
        self._result_types = ["unknown", "succeed", "failed", "terminated"]
        common.assert_value_in_list(t, self._result_types)
        self._result = t

    @property
    def result(self):
        return self._result

    @result.setter
    def result(self, result):
        if result not in self._result_types:
            raise ValueError
        self._result = result


class ComposedRobotInterface:
    def __init__(self, logger):
        self._logger = logger

        self._model_interfaces = {"left": None, "right": None, "dual": None}
        self._model_remedies = {"left": None, "right": None, "dual": None}
        self._model_remedy_timeouts = {"left": 0, "right": 0, "dual": 0}

        self._rosbag_interfaces = {"left": None, "right": None, "dual": None}

        self._paused = False
        self._force_stopped = False
        self._skipped = False

        self.franka_hand_interface = FrankaGripperInterface()
        self.franka_arm_interface = FrankaArmsInterface()

        self._ros_msg_interface = ROSMsgInterface()

        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self.franka_hand_interface)
        self._executor.add_node(self.franka_arm_interface)
        self._executor.add_node(self._ros_msg_interface)

        self._executor_thread = threading.Thread(target=self._spin_executor)
        self._executor_thread.start()

    def get_joint_positions_observation(self, arm_id):
        if arm_id == "left":
            return np.array(self._ros_msg_interface.get_left_arm_observation()["joint_positions"])
        elif arm_id == "right":
            return np.array(self._ros_msg_interface.get_right_arm_observation()["joint_positions"])
        else:
            return np.array(self._ros_msg_interface.get_dual_arm_observation()["joint_positions"])

    def get_cartesian_pose_observation(self, arm_id):
        if arm_id == "left":
            return np.array(self._ros_msg_interface.get_left_arm_observation()["ee_poses"])
        elif arm_id == "right":
            return np.array(self._ros_msg_interface.get_right_arm_observation()["ee_poses"])
        else:
            return np.array(self._ros_msg_interface.get_dual_arm_observation()["ee_poses"])

    def shutdown(self):
        self._executor.shutdown()
        self._executor_thread.join()

    def _spin_executor(self):
        try:
            self._executor.spin()
        except Exception as e:
            common.print_error(f"Executor stopped with exception: {e}")
        finally:
            pass

    def set_left_gripper_initial_state(self, is_left_gripper_closed):
        self._logger.info(f"💡 Set left gripper initial closed = {is_left_gripper_closed}")
        self._ros_msg_interface.set_left_gripper_initial_state(is_left_gripper_closed)
        self.franka_hand_interface.set_left_gripper_initial_state(is_left_gripper_closed)

    def set_right_gripper_initial_state(self, is_right_gripper_closed):
        self._logger.info(f"💡 Set right gripper initial closed = {is_right_gripper_closed}")
        self._ros_msg_interface.set_right_gripper_initial_state(is_right_gripper_closed)
        self.franka_hand_interface.set_right_gripper_initial_state(is_right_gripper_closed)

    def set_dual_gripper_initial_state(self, is_left_gripper_closed, is_right_gripper_closed):
        self._logger.info(f"💡 Set initial closed, left = {is_left_gripper_closed}, right = {is_right_gripper_closed}")
        self._ros_msg_interface.set_gripper_initial_state(is_left_gripper_closed, is_right_gripper_closed)
        self.franka_hand_interface.set_gripper_initial_state(is_left_gripper_closed, is_right_gripper_closed)

    def start_model_execution(self, arm_id, smooth=False, step_length_array=None):
        execution_result = ExecutionResult()
        if self._model_interfaces[arm_id] is None:
            self._logger.error("⛔ Cannot execute model when model interface is None")
            execution_result.result = "failed"
            return execution_result

        previous_actions = collections.deque(maxlen=10)

        monitor = RobotStateMonitor(self._model_remedy_timeouts[arm_id])
        while rclpy.ok():
            if self._force_stopped:
                self._logger.warning("🔴 Model execution terminated as 'stop' is triggered")
                execution_result.result = "terminated"
                return execution_result

            if self._skipped:
                self._skipped = False
                self._logger.warning("🔵 Model execution completed as 'skip' is triggered")
                execution_result.result = "succeed"
                return execution_result

            if self._paused:
                self._logger.warning("🟡 Model execution is in pausing ...")
                time.sleep(1)
                continue

            if not self._ros_msg_interface.check_observation_available():
                time.sleep(0.001)
                continue

            if arm_id == "left":
                observation = self._ros_msg_interface.get_left_arm_observation()
            elif arm_id == "right":
                observation = self._ros_msg_interface.get_right_arm_observation()
            elif arm_id == "dual":
                observation = self._ros_msg_interface.get_dual_arm_observation()
            else:
                raise KeyError

            action, all_completed, clear_obs = self._model_interfaces[arm_id].get_action(observation)

            if all_completed:
                execution_result.result = "succeed"
                return execution_result

            monitor.set_current_action(action)
            if monitor.is_abnormal:
                if self._model_remedies[arm_id] is not None:
                    self._logger.warning("🟡 Abnormal stall detected, try to remedy ...")
                    if isinstance(self._model_remedies[arm_id], list):
                        raise NotImplementedError("Multiple remedies are not supported yet")

                    if self._model_remedies[arm_id] == "open_gripper":
                        if arm_id == "left":
                            self.franka_hand_interface.open_left_gripper()
                        elif arm_id == "right":
                            self.franka_hand_interface.open_right_gripper()
                        elif arm_id == "dual":
                            self.franka_hand_interface.open_grippers()
                        else:
                            raise KeyError
                    elif self._model_remedies[arm_id] == "close_gripper":
                        if arm_id == "left":
                            self.franka_hand_interface.close_left_gripper()
                        elif arm_id == "right":
                            self.franka_hand_interface.close_right_gripper()
                        elif arm_id == "dual":
                            self.franka_hand_interface.close_grippers()
                        else:
                            raise KeyError
                    elif self._model_remedies[arm_id] == "skip":
                        self._skipped = True
                    elif self._model_remedies[arm_id] == "reset":
                        raise NotImplementedError
                    else:
                        raise NotImplementedError
                    monitor.is_abnormal = False
                else:
                    self._logger.warning(f"🟠 Abnormal detected but no remedy method was defined for {arm_id}")

            if smooth:
                current_action = self._interpolate_action(arm_id, previous_actions, action, step_length_array)
            else:
                current_action = action

            previous_actions.append(current_action)
            self._publish_action(current_action, arm_id)

            time.sleep(0.06)

    def start_bag_execution(self, arm_id, smooth=False, step_length_array=None):
        execution_result = ExecutionResult()
        if self._rosbag_interfaces[arm_id] is None:
            common.print_error("Cannot execute bag when bag interface is None")
            execution_result.result = "failed"
            return execution_result

        previous_actions = collections.deque(maxlen=10)
        while rclpy.ok():
            if self._force_stopped:
                self._rosbag_interfaces[arm_id].stop()
                common.print_warning("Bag execution terminated as 'stop' is triggered")
                execution_result.result = "terminated"
                return execution_result

            if self._skipped:
                self._skipped = False
                self._rosbag_interfaces[arm_id].stop()
                common.print_warning("Bag execution completed as 'skip' is triggered")
                execution_result.result = "succeed"
                return execution_result

            if self._paused:
                self._logger.warning("Bag execution is in pausing ...")
                time.sleep(1)
                continue

            if smooth:
                if len(previous_actions) == 0:
                    action, all_completed = self._rosbag_interfaces[arm_id].get_action()
                else:
                    action, all_completed = self._rosbag_interfaces[arm_id].get_action(previous_actions[-1])
            else:
                action, all_completed = self._rosbag_interfaces[arm_id].get_action()

            if all_completed:
                execution_result.result = "succeed"
                return execution_result

            if smooth:
                current_action = self._interpolate_action(arm_id, previous_actions, action, step_length_array)
            else:
                current_action = action

            self._publish_action(current_action, arm_id)
            previous_actions.append(current_action)
            time.sleep(0.01)

    def skip(self):
        self._skipped = True

    def force_stop(self):
        self._force_stopped = True
        self.franka_arm_interface.e_stop()

    def release_stop(self):
        self._force_stopped = False
        self.franka_arm_interface.release_stop()

    def pause(self):
        if self._paused:
            common.print_warning("Robot interface is already paused")
            return

        common.print_info("Robot interface is paused")
        self._paused = True
        self.franka_arm_interface.pause()

    @property
    def is_paused(self):
        return self._paused

    def resume(self):
        if not self.is_paused:
            common.print_warning("Robot interface is not in pause")
            return

        self._paused = False
        common.print_info("Robot interface is resumed")
        self.franka_arm_interface.resume()

    def set_model_interface(self, arm_id, model_interface, remedies=None, remedy_timeout=5):
        self._model_interfaces[arm_id] = model_interface
        if remedies is not None:
            if isinstance(remedies, list):
                for r in remedies:
                    common.assert_value_in_list(r, ["open_gripper", "close_gripper", "skip"])
            elif isinstance(remedies, str):
                common.assert_value_in_list(remedies, ["open_gripper", "close_gripper", "skip"])
            else:
                raise TypeError(f"Remedies should be of list or str format, but got {type(remedies)}")

            assert remedy_timeout > 0
            self._model_remedies[arm_id] = remedies
            self._model_remedy_timeouts[arm_id] = remedy_timeout

    def unset_model_interface(self, arm_id):
        self._model_interfaces[arm_id] = None
        self._model_remedies[arm_id] = None
        self._model_remedy_timeouts[arm_id] = 0

    def set_rosbag_interface(self, arm_id, rosbag_interface):
        self._rosbag_interfaces[arm_id] = rosbag_interface

    def execute_joint_trajectory(self, trajectory_info, arm_id):
        if arm_id == "dual":
            return self._dual_arm_execute_joint_trajectory(trajectory_info)
        elif arm_id == "left":
            return self._left_arm_execute_joint_trajectory(trajectory_info)
        elif arm_id == "right":
            return self._right_arm_execute_joint_trajectory(trajectory_info)
        else:
            raise KeyError

    def reset_arm(self, arm_id):
        if arm_id == "dual":
            return self.franka_arm_interface.reset_arms()
        elif arm_id == "left":
            return self.franka_arm_interface.reset_left_arm()
        elif arm_id == "right":
            return self.franka_arm_interface.reset_right_arm()
        else:
            raise KeyError

    def _detached_gripper_control(self, arm_id, gripper_actions):
        if not gripper_actions:
            return

        for wait_time, cmd in gripper_actions.items():
            slept_time = 0

            if self._force_stopped:
                return

            while rclpy.ok():
                if self._force_stopped:
                    return

                time.sleep(0.01)
                if not self.is_paused:
                    slept_time += 0.01

                if slept_time >= wait_time:
                    break

            if isinstance(cmd, float):
                if arm_id == "left":
                    self.franka_hand_interface.send_left_gripper_goal_no_wait(cmd)
                else:
                    self.franka_hand_interface.send_right_gripper_goal_no_wait(cmd)
            elif isinstance(cmd, list):
                assert arm_id == "dual" and len(cmd) == 2
                self.franka_hand_interface.send_left_gripper_goal_no_wait(cmd[0])
                self.franka_hand_interface.send_right_gripper_goal_no_wait(cmd[1])
            else:
                raise NotImplementedError

    def _left_arm_execute_joint_trajectory(self, trajectory_info):
        goal_msg = self._create_execute_joint_waypoints_goal("left")
        goal_msg.trajectory.points, gripper_actions = self._compose_trajectory(trajectory_info)

        gripper_thread = threading.Thread(
            target=self._detached_gripper_control,
            args=(
                "left",
                gripper_actions,
            ),
        )
        gripper_thread.start()

        return self.franka_arm_interface.left_arm_execute_trajectory(goal_msg)

    def _right_arm_execute_joint_trajectory(self, trajectory_info):
        goal_msg = self._create_execute_joint_waypoints_goal("right")
        goal_msg.trajectory.points, gripper_actions = self._compose_trajectory(trajectory_info)

        gripper_thread = threading.Thread(
            target=self._detached_gripper_control,
            args=(
                "right",
                gripper_actions,
            ),
        )
        gripper_thread.start()

        return self.franka_arm_interface.right_arm_execute_trajectory(goal_msg)

    def _dual_arm_execute_joint_trajectory(self, trajectory_info):
        left_goal = self._create_execute_joint_waypoints_goal("left")
        right_goal = self._create_execute_joint_waypoints_goal("right")
        left_goal.trajectory.points, right_goal.trajectory.points, gripper_actions = self._compose_dual_arm_trajectory(
            trajectory_info
        )

        gripper_thread = threading.Thread(
            target=self._detached_gripper_control,
            args=(
                "dual",
                gripper_actions,
            ),
        )
        gripper_thread.start()

        return self.franka_arm_interface.dual_arm_execute_trajectory(left_goal, right_goal)

    @staticmethod
    def _create_execute_joint_waypoints_goal(arm_id):
        common.assert_value_in_list(arm_id, ["left", "right"])
        goal_msg = ExecuteJointWaypoints.Goal()
        goal_msg.trajectory.joint_names = [
            f"{arm_id}_arm_joint1",
            f"{arm_id}_arm_joint2",
            f"{arm_id}_arm_joint3",
            f"{arm_id}_arm_joint4",
            f"{arm_id}_arm_joint5",
            f"{arm_id}_arm_joint6",
            f"{arm_id}_arm_joint7",
        ]
        goal_msg.allow_optimization = False
        goal_msg.visualize_only = False
        return goal_msg

    @staticmethod
    def _compose_trajectory(trajectory_info):
        joint_positions = trajectory_info["joint_positions"]
        time_from_start = trajectory_info["time_from_start"]
        assert len(joint_positions) == len(time_from_start), common.print_error("Number mismatch")
        assert len(joint_positions) >= 1

        points = []
        gripper_actions = {}

        last_time_from_start = 0
        for position, t in zip(joint_positions, time_from_start):
            assert len(position) == 7 or len(position) == 8  # Franka arm DOF
            assert t > last_time_from_start, common.print_error("Time from start (>0) should be monotonically increase")

            if len(position) == 8:
                gripper_actions[t - last_time_from_start] = position[-1]

            p = JointTrajectoryPoint()
            p.positions = list(map(float, position[:7]))
            p.time_from_start = Duration(seconds=t).to_msg()
            points.append(p)

            last_time_from_start = t

        return points, gripper_actions

    @staticmethod
    def _compose_dual_arm_trajectory(trajectory_info):
        joint_positions = trajectory_info["joint_positions"]
        time_from_start = trajectory_info["time_from_start"]
        assert len(joint_positions) == len(time_from_start), common.print_error("Number mismatch")
        assert len(joint_positions) >= 1

        left_points = []
        right_points = []
        gripper_actions = {}

        last_time_from_start = 0
        for position, t in zip(joint_positions, time_from_start):
            assert len(position) == 14 or len(position) == 16  # Franka arm DOF x2 + with/wo gripper cmd
            assert t > last_time_from_start, common.print_error("Time from start (>0) should be monotonically increase")

            position = list(map(float, position))

            if len(position) == 16:
                gripper_actions[t - last_time_from_start] = [position[8], position[-1]]

            t_msg = Duration(seconds=t).to_msg()

            p_left = JointTrajectoryPoint()
            p_left.positions = position[:7]

            p_left.time_from_start = t_msg
            left_points.append(p_left)

            p_right = JointTrajectoryPoint()
            if len(position) == 14:
                p_right.positions = position[7:]
            else:
                p_right.positions = position[8:15]

            p_right.time_from_start = t_msg
            right_points.append(p_right)

            last_time_from_start = t

        return left_points, right_points, gripper_actions

    def _publish_action(self, action, arm_id):
        if arm_id == "left":
            left_arm_action = list(map(float, action[:7]))
            left_gripper_action = action[7]
            self.franka_hand_interface.send_left_gripper_goal(left_gripper_action)
            self.franka_arm_interface.publish_arm_action("left", left_arm_action)
        elif arm_id == "right":
            right_arm_action = list(map(float, action[:7]))
            right_gripper_action = action[7]
            self.franka_hand_interface.send_right_gripper_goal(right_gripper_action)
            self.franka_arm_interface.publish_arm_action("right", right_arm_action)
        else:
            left_arm_action = list(map(float, action[:7]))
            left_gripper_action = action[7]
            right_arm_action = list(map(float, action[8:15]))
            right_gripper_action = action[15]

            self.franka_hand_interface.send_left_gripper_goal(left_gripper_action)
            self.franka_hand_interface.send_right_gripper_goal(right_gripper_action)

            self.franka_arm_interface.publish_arm_action("left", left_arm_action)
            self.franka_arm_interface.publish_arm_action("right", right_arm_action)

    @staticmethod
    def _apply_low_pass_filter(actions, window_size=7):
        """Apply a simple moving average filter to smooth the actions of an arm."""
        if len(actions) < window_size:
            return actions

        padded_actions = np.pad(actions, ((window_size // 2, window_size // 2), (0, 0)), mode="edge")
        weights = np.ones(window_size) / window_size
        filtered_actions = np.apply_along_axis(
            lambda m: np.convolve(m, weights, mode="valid"), axis=0, arr=padded_actions
        )

        return filtered_actions

    def _interpolate_action(
        self, arm_id, prev_actions, curr_action, step_length_array, min_step_length=0.002, max_speed=0.01
    ):
        if curr_action is None:
            raise ValueError("Current action to be interpolated should not be none")

        if len(prev_actions) == 0:
            return curr_action

        assert step_length_array is not None and len(step_length_array) == 7
        steps = np.array(step_length_array)
        assert np.all(steps > 0), "Array contains elements that are not greater than 0"

        if arm_id == "left" or arm_id == "right":
            assert len(curr_action) == 8, common.print_error(f"Current action length should not be {len(curr_action)}")

            curr_action = np.array(curr_action)
            prev_actions = np.array(prev_actions)

            curr_arm_action = curr_action[np.newaxis, :7]
            curr_gripper_action = curr_action[7]

            prev_arm_actions = prev_actions[:, :7]

            combined_arm_actions = np.concatenate((prev_arm_actions, curr_arm_action))
            curr_arm_action_filtered = self._apply_low_pass_filter(combined_arm_actions)[-1]

            diff = np.abs(curr_arm_action_filtered - prev_arm_actions[-1])
            # Adjust step length based on the difference and max speed
            adjusted_steps = np.clip(diff / max_speed, min_step_length, steps)
            step = np.ceil(diff / adjusted_steps).astype(int)

            if np.all(step <= 1):
                interpolated_action = curr_action
            else:
                new_arm_actions = np.linspace(prev_arm_actions[-1], curr_arm_action_filtered, np.max(step) + 1)
                interpolated_arm_action = new_arm_actions[1]

                # Ensure the interpolated action does not exceed max speed
                interpolated_diff = np.abs(interpolated_arm_action - prev_arm_actions[-1])
                if np.any(interpolated_diff > max_speed):
                    interpolated_arm_action = prev_arm_actions[-1] + np.sign(interpolated_diff) * max_speed

                interpolated_action = np.append(interpolated_arm_action, curr_gripper_action)
        else:
            left_interpolated_action = self._interpolate_action(
                "left", prev_actions[:, 8], curr_action[:8], step_length_array, min_step_length, max_speed
            )
            right_interpolated_action = self._interpolate_action(
                "right", prev_actions[:, 8:], curr_action[8:], step_length_array, min_step_length, max_speed
            )

            interpolated_action = np.concatenate((left_interpolated_action, right_interpolated_action))

        return interpolated_action
