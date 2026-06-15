'''
robot interface将会根据model_interface的yaml文件来选择控制双臂或单臂；
- 其配置文件同样来自model_interface
- 根据接收到的是model_interface还是ReliabilityTester来决定当前是只观测获取observation还是也会pub机器人运动指令
'''
import time
import cv2
import rclpy
import rclpy.qos as qos
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from cv_bridge import CvBridge
import numpy as np
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import CompressedImage, JointState, PointCloud2
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped, WrenchStamped, Wrench
from franka_msgs.action import Grasp
from minder1_msgs.action import ExecuteJointPositions
from utils.point_cloud_converter import fast_read_points
from agents.model_tester import ModelInterface, ReliabilityTester
from geometry_msgs.msg import Vector3
from mpl_tools import common, data_processing
from scipy.spatial.transform import Rotation as R

class RobotInterface(Node):
    def __init__(self, model_interface):
        super().__init__("minder1_policy_learning_robot_interface")
        assert (isinstance(model_interface, ModelInterface) or isinstance(model_interface, ReliabilityTester))
        if isinstance(model_interface, ModelInterface):
            self.for_observation_only = False
        else:
            self.for_observation_only = True
        self.model_interface = model_interface
        self.arm_id = self.model_interface.get_arm_id()
        assert self.arm_id in ["left", "right", "dual"]

        config_path = self.model_interface.get_config_path()
        self.configs = common.load_omega_config(config_path)
        self.image_size = (self.configs["image_input_width"], self.configs["image_input_height"])
        common.print_info(f"Images obtained from ROS are resized to: {self.image_size}")

        self._bridge = CvBridge()

        self.observation = None

        self._image_subscribers = []
        self._joint_state_subscribers = []
        self.ee_pose_subscribers = []
        self.ee_wrench_subscribers = []
        self.point_cloud_subscribers = []

        self.arm_joint_state_publishers = {}
        self.arm_ee_pose_state_publishers = {}
        self.arm_ee_wrench_state_publishers = {}
        self.arm_action_clients = {}
        self.gripper_action_clients = {}

        # topics[topic_name]->topic_ros_type
        # topic_keys[topic_name]->topic_sequence_key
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
            if "gripper" in k:
                # By default, the gripper is open on initialization
                self.joint_state_observations[k] = np.array([1.0])
            else:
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

        if self.configs["action_type"] in ["joint", "joint_wrench"]:
            if self.arm_id == "left":
                self.arm_joint_command_topics = {
                    "/left_arm/control_interface/joint_commands": JointState,
                }
            elif self.arm_id == "right":
                self.arm_joint_command_topics = {
                    "/right_arm/control_interface/joint_commands": JointState,
                }
            else:
                self.arm_joint_command_topics = {
                    "/left_arm/control_interface/joint_commands": JointState,
                    "/right_arm/control_interface/joint_commands": JointState,
                }
        elif self.configs["action_type"] in ["ee_pose", "ee_pose_wrench"]:
            if self.arm_id == "left":
                self.arm_ee_pose_command_topics = {
                    "/left_arm/control_interface/external_pose_commands": PoseStamped,}
            elif self.arm_id == "right":
                self.arm_ee_pose_command_topics = {
                    "/right_arm/control_interface/external_pose_commands": PoseStamped,}
            else:
                self.arm_ee_pose_command_topics = {
                    "/left_arm/control_interface/external_pose_commands": PoseStamped,
                    "/right_arm/control_interface/external_pose_commands": PoseStamped,}

        if "wrench" in self.configs["action_type"]:
            if self.arm_id == "left":
                self.arm_wrench_command_topics = {
                    "/left_arm/control_interface/desired_wrench_commands": WrenchStamped,}
            elif self.arm_id == "right":
                self.arm_wrench_command_topics = {
                    "/right_arm/control_interface/desired_wrench_commands": WrenchStamped,}
            else:
                self.arm_wrench_command_topics = {
                    "/left_arm/control_interface/desired_wrench_commands": WrenchStamped,
                    "/right_arm/control_interface/desired_wrench_commands": WrenchStamped,
                }

        if self.arm_id == "left":
            self.arm_joint_command_test_topics = {
                "/left_arm/control_interface/joint_test_commands": JointState,
            }
            self.arm_command_actions = {
                "/left_arm/control_interface/execute/joint/positions": ExecuteJointPositions,
            }
            self.gripper_command_actions = {
                "/left_arm/franka_gripper_interface/grasp": Grasp,
            }
        elif self.arm_id == "right":
            self.arm_joint_command_test_topics = {
                "/right_arm/control_interface/joint_test_commands": JointState,
            }
            self.arm_command_actions = {
                "/right_arm/control_interface/execute/joint/positions": ExecuteJointPositions,
            }
            self.gripper_command_actions = {
                "/right_arm/franka_gripper_interface/grasp": Grasp,
            }
        else:
            self.arm_joint_command_test_topics = {
                "/left_arm/control_interface/joint_test_commands": JointState,
                "/right_arm/control_interface/joint_test_commands": JointState,
            }
            self.arm_command_actions = {
                "/left_arm/control_interface/execute/joint/positions": ExecuteJointPositions,
                "/right_arm/control_interface/execute/joint/positions": ExecuteJointPositions,
            }
            self.gripper_command_actions = {
                "/left_arm/franka_gripper_interface/grasp": Grasp,
                "/right_arm/franka_gripper_interface/grasp": Grasp,
            }

        self.left_arm_finished = True
        self.right_arm_finished = True

        self.is_left_gripper_open = True
        self.is_right_gripper_open = True
        self.left_gripper_finished = True
        self.right_gripper_finished = True

        self._need_new_obs = True

        self._callback_groups = {}
        for k in {*self.image_topics, *self.joint_state_topics, *self.ee_pose_topics, *self.ee_wrench_topics}:
            self._callback_groups[k] = MutuallyExclusiveCallbackGroup()

        if "point_clouds_sequence" in self.configs:
            for k in self.point_cloud_topics:
                self._callback_groups[k] = MutuallyExclusiveCallbackGroup()

        self._act_cb_group = MutuallyExclusiveCallbackGroup()

        qos_profile = rclpy.qos.QoSProfile(
            depth=5, history=qos.QoSHistoryPolicy.KEEP_LAST, reliability=qos.ReliabilityPolicy.RELIABLE
        )

        for k, v in self.image_topics.items():
            if v == "CompressedImage":
                image_subscriber = self.create_subscription(
                    CompressedImage,
                    k,
                    self.create_image_callback(k),
                    qos_profile,
                    callback_group=self._callback_groups[k],
                )
            elif v == "CompressedDepthImage":
                image_subscriber = self.create_subscription(
                    CompressedImage,
                    k,
                    self.create_depth_image_callback(k),
                    qos_profile,
                    callback_group=self._callback_groups[k],
                )
            else:
                raise ValueError
            self._image_subscribers.append(image_subscriber)

        for k, v in self.joint_state_topics.items():
            if v == "JointState":
                v = JointState
            elif v == "Bool":
                v = Bool
            else:
                raise ValueError(f"Msg type {v} is unknown for joint state topics")
            js_subscriber = self.create_subscription(
                v, k, self.create_joint_state_callback(k), qos_profile, callback_group=self._callback_groups[k]
            )
            self._joint_state_subscribers.append(js_subscriber)

        for k, v in self.ee_pose_topics.items():
            if v == "PoseStamped":
                v = PoseStamped
            else:
                raise ValueError(f"Msg type {v} is unknown for ee pose topics")
            pose_subscriber = self.create_subscription(
                v, k, self.create_ee_pose_callback(k), qos_profile, callback_group=self._callback_groups[k]
            )
            self.ee_pose_subscribers.append(pose_subscriber)

        for k, v in self.ee_wrench_topics.items():
            if v == "WrenchStamped":
                v = WrenchStamped
            else:
                raise ValueError
            wrench_subscriber = self.create_subscription(
                v, k, self.create_ee_wrench_callback(k), qos_profile, callback_group=self._callback_groups[k]
            )
            self.ee_wrench_subscribers.append(wrench_subscriber)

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
                self.point_cloud_subscribers.append(point_cloud_subscriber)

        self._full_joint_state_observations = None

        # this part is for controlling the robot autonomously
        if not self.for_observation_only:
            average_frame_time = round(self.configs["average_interframe_time"], 3)
            self._act_timer = self.create_timer(average_frame_time * self.configs["data_skip_frames"],
                                                self.act_callback, callback_group=self._act_cb_group)

            if "reset_action" in self.configs:
                self.reset_action = list(self.configs["reset_action"])
            else:
                self.reset_action = None
            # create action command publisher (joint/ee_pose/wrench)
            if self.configs["action_type"] in ["joint", "joint_wrench"]:
                arm_joint_command_topics = (
                    self.arm_joint_command_test_topics if self.configs["debug"] else self.arm_joint_command_topics
                )
                for k, v in arm_joint_command_topics.items():
                    publisher = self.create_publisher(v, k, 10)
                    if "left" in k and "right" not in k:
                        self.arm_joint_state_publishers["left"] = publisher
                    elif "right" in k and "left" not in k:
                        self.arm_joint_state_publishers["right"] = publisher
                    else:
                        raise KeyError(f"Ambiguous key for arm joint commands: {k}")
            elif self.configs["action_type"] in ["ee_pose", "ee_pose_wrench"]:
                for k, v in self.arm_ee_pose_command_topics.items():
                    publisher = self.create_publisher(v, k, 10)
                    if "left" in k and "right" not in k:
                        self.arm_ee_pose_state_publishers["left"] = publisher
                    elif "right" in k and "left" not in k:
                        self.arm_ee_pose_state_publishers["right"] = publisher
                    else:
                        raise KeyError(f"Ambiguous key for arm ee_pose commands: {k}")
            if "wrench" in self.configs["action_type"]:
                for k, v in self.arm_wrench_command_topics.items():
                    publisher = self.create_publisher(v, k, 10)
                    if "left" in k and "right" not in k:
                        self.arm_ee_wrench_state_publishers["left"] = publisher
                    elif "right" in k and "left" not in k:
                        self.arm_ee_wrench_state_publishers["right"] = publisher
                    else:
                        raise KeyError(f"Ambiguous key for arm wrench commands: {k}")

            for k, v in self.arm_command_actions.items():
                client = ActionClient(self, v, k)
                if "left" in k and "right" not in k:
                    self.arm_action_clients["left"] = client
                elif "right" in k and "left" not in k:
                    self.arm_action_clients["right"] = client
                else:
                    raise KeyError(f"Ambiguous key for gripper action client: {k}")

            for k, v in self.gripper_command_actions.items():
                client = ActionClient(self, v, k)
                if "left" in k and "right" not in k:
                    self.gripper_action_clients["left"] = client
                elif "right" in k and "left" not in k:
                    self.gripper_action_clients["right"] = client
                else:
                    raise KeyError(f"Ambiguous key for gripper action client: {k}")

            if self.arm_id == "left":
                self.reset_left_grippers()
            elif self.arm_id == "right":
                self.reset_right_grippers()
            else:
                self.reset_grippers()

            self.has_reset_done = True
        else:
            average_frame_time = round(self.configs["average_interframe_time"], 3)
            self._test_timer = self.create_timer(average_frame_time, self.test_reliability__callback,
                                                callback_group=self._act_cb_group)
            self.reliability_publisher = self.create_publisher(Vector3, "reliability_result", qos_profile)

    def act_callback(self):
        if not self.check_observation_available():
            self.get_logger().info("Observation not ready ...")
            return

        observation = self.get_observation()
        action, all_completed = self.model_interface.get_action(observation)

        if all_completed:
            if not self.has_reset_done and self.reset_action is not None:
                if self.arm_id == "left":
                    self.reset_left_grippers()
                    self.reset_left_arms()
                elif self.arm_id == "right":
                    self.reset_right_grippers()
                    self.reset_right_arms()
                else:
                    self.reset_grippers()
                    self.reset_arms()

                self.has_reset_done = True
        else:
            if self.arm_id == "left":
                self.publish_left_action(action)
            elif self.arm_id == "right":
                self.publish_right_action(action)
            else:
                self.publish_action(action)

            self.has_reset_done = False

    def test_reliability__callback(self):
        if not self.check_observation_available():
            self.get_logger().info("Observation not ready ...")
            return

        observation = self.get_observation()
        result = self.model_interface.get_reliability(observation)
        if result:
            reliability_msg = Vector3()
            reliability_msg.x = result["q"].item()
            reliability_msg.y = result["p"].item()
            reliability_msg.z = result["E_median"].item()
            self.reliability_publisher.publish(reliability_msg)
            self.get_logger().info("Reliability result published.")

    def reset_arms(self):
        self.left_arm_finished = False
        self.right_arm_finished = False

        relative_action = [0, -0.005, 0, 0, 0, 0, 0]
        self.call_arm_action_client("left", list(map(float, relative_action)), 1)
        self.call_arm_action_client("right", list(map(float, relative_action)), 1)

        while rclpy.ok():
            if self.left_arm_finished and self.right_arm_finished:
                break
        time.sleep(0.5)

        self.left_arm_finished = False
        self.right_arm_finished = False

        self.call_arm_action_client("left", list(map(float, self.reset_action[:7])), 0)
        self.call_arm_action_client("right", list(map(float, self.reset_action[8:15])), 0)

        while rclpy.ok():
            if self.left_arm_finished and self.right_arm_finished:
                break

    def reset_left_arms(self):
        self.left_arm_finished = False

        relative_action = [0, -0.005, 0, 0, 0, 0, 0]
        self.call_arm_action_client("left", list(map(float, relative_action)), 1)

        while rclpy.ok():
            if self.left_arm_finished:
                break
        time.sleep(0.5)

        self.left_arm_finished = False

        self.call_arm_action_client("left", list(map(float, self.reset_action[:7])), 0)

        while rclpy.ok():
            if self.left_arm_finished:
                break

    def reset_right_arms(self):
        self.right_arm_finished = False

        relative_action = [0, -0.005, 0, 0, 0, 0, 0]
        self.call_arm_action_client("right", list(map(float, relative_action)), 1)

        while rclpy.ok():
            if self.right_arm_finished:
                break
        time.sleep(0.5)

        self.right_arm_finished = False

        self.call_arm_action_client("right", list(map(float, self.reset_action[:7])), 0)

        while rclpy.ok():
            if self.right_arm_finished:
                break

    def reset_grippers(self):
        self.left_gripper_finished = False
        self.right_gripper_finished = False

        self.call_gripper_action_client("left", "open")
        self.call_gripper_action_client("right", "open")

        self.is_left_gripper_open = True
        self.is_right_gripper_open = True

    def reset_left_grippers(self):
        self.left_gripper_finished = False

        self.call_gripper_action_client("left", "open")

        self.is_left_gripper_open = True

    def reset_right_grippers(self):
        self.right_gripper_finished = False

        self.call_gripper_action_client("right", "open")

        self.is_right_gripper_open = True

    def publish_action(self, action):
        stamp = self.get_clock().now().to_msg()
        if self.configs["action_type"] == "ee_pose":
            left_arm_action = list(map(float, action[:9]))
            left_gripper_action = action[9]
            right_arm_action = list(map(float, action[10:19]))
            right_gripper_action = action[19]

            self.send_left_gripper_goal(left_gripper_action)
            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)
            self._publish_arm_action("right", right_arm_action, stamp)

        elif self.configs["action_type"] == "ee_pose_wrench":
            left_arm_action = list(map(float, action[:9]))
            left_arm_wrench = list(map(float, action[9:15]))
            left_gripper_action = action[15]
            right_arm_action = list(map(float, action[16:25]))
            right_arm_wrench = list(map(float, action[25:31]))
            right_gripper_action = action[31]

            self.send_left_gripper_goal(left_gripper_action)
            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)
            self._publish_arm_action("right", right_arm_action, stamp)
            self._publish_arm_wrench("left", left_arm_wrench, stamp)
            self._publish_arm_wrench("right", right_arm_wrench, stamp)

        elif self.configs["action_type"] == "joint":
            left_arm_action = list(map(float, action[:7]))
            left_gripper_action = action[7]
            right_arm_action = list(map(float, action[8:15]))
            right_gripper_action = action[15]

            self.send_left_gripper_goal(left_gripper_action)
            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)
            self._publish_arm_action("right", right_arm_action, stamp)

        elif self.configs["action_type"] == "joint_wrench":
            left_arm_action = list(map(float, action[:7]))
            left_arm_wrench = list(map(float, action[7:13]))
            left_gripper_action = action[13]
            right_arm_action = list(map(float, action[14:21]))
            right_arm_wrench = list(map(float, action[21:27]))
            right_gripper_action = action[27]

            self.send_left_gripper_goal(left_gripper_action)
            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)
            self._publish_arm_action("right", right_arm_action, stamp)
            self._publish_arm_wrench("left", left_arm_wrench, stamp)
            self._publish_arm_wrench("right", right_arm_wrench, stamp)

    def publish_left_action(self, action):
        stamp = self.get_clock().now().to_msg()
        if self.configs["action_type"] == "ee_pose":
            left_arm_action = list(map(float, action[:9]))
            left_gripper_action = action[9]

            self.send_left_gripper_goal(left_gripper_action)
            self.wait_for_left_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)

        elif self.configs["action_type"] == "ee_pose_wrench":
            left_arm_action = list(map(float, action[:9]))
            left_arm_wrench = list(map(float, action[9:15]))
            left_gripper_action = action[15]

            self.send_left_gripper_goal(left_gripper_action)
            self.wait_for_left_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)
            self._publish_arm_wrench("left", left_arm_wrench, stamp)

        elif self.configs["action_type"] == "joint":
            left_arm_action = list(map(float, action[:7]))
            left_gripper_action = action[7]

            self.send_left_gripper_goal(left_gripper_action)
            self.wait_for_left_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)

        elif self.configs["action_type"] == "joint_wrench":
            left_arm_action = list(map(float, action[:7]))
            left_arm_wrench = list(map(float, action[7:13]))
            left_gripper_action = action[13]

            self.send_left_gripper_goal(left_gripper_action)
            self.wait_for_left_gripper_action_finish()

            self._publish_arm_action("left", left_arm_action, stamp)
            self._publish_arm_wrench("left", left_arm_wrench, stamp)

    def publish_right_action(self, action):
        stamp = self.get_clock().now().to_msg()
        if self.configs["action_type"] == "ee_pose":
            right_arm_action = list(map(float, action[:9]))
            right_gripper_action = action[9]

            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_right_gripper_action_finish()

            self._publish_arm_action("right", right_arm_action, stamp)

        elif self.configs["action_type"] == "ee_pose_wrench":
            right_arm_action = list(map(float, action[:9]))
            right_arm_wrench = list(map(float, action[9:15]))
            right_gripper_action = action[15]

            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_right_gripper_action_finish()

            self._publish_arm_action("right", right_arm_action, stamp)
            self._publish_arm_wrench("right", right_arm_wrench, stamp)

        elif self.configs["action_type"] == "joint":
            right_arm_action = list(map(float, action[:7]))
            right_gripper_action = action[7]

            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_right_gripper_action_finish()

            self._publish_arm_action("right", right_arm_action, stamp)

        elif self.configs["action_type"] == "joint_wrench":
            right_arm_action = list(map(float, action[:7]))
            right_arm_wrench = list(map(float, action[7:13]))
            right_gripper_action = action[13]

            self.send_right_gripper_goal(right_gripper_action)
            self.wait_for_right_gripper_action_finish()

            self._publish_arm_action("right", right_arm_action, stamp)
            self._publish_arm_wrench("right", right_arm_wrench, stamp)

    def send_left_gripper_goal(self, gripper_action):
        if self.is_left_gripper_open and gripper_action < self.configs["gripper_state_threshold"]:
            self.left_gripper_finished = False
            self.call_gripper_action_client("left", "close")

        if not self.is_left_gripper_open and gripper_action >= self.configs["gripper_state_threshold"]:
            self.left_gripper_finished = False
            self.call_gripper_action_client("left", "open")

    def send_right_gripper_goal(self, gripper_action):
        if self.is_right_gripper_open and gripper_action < self.configs["gripper_state_threshold"]:
            self.right_gripper_finished = False
            self.call_gripper_action_client("right", "close")

        if not self.is_right_gripper_open and gripper_action >= self.configs["gripper_state_threshold"]:
            self.right_gripper_finished = False
            self.call_gripper_action_client("right", "open")

    def wait_for_gripper_action_finish(self, timeout=6):
        start_time = time.time()

        while rclpy.ok():
            if self.left_gripper_finished and self.right_gripper_finished:
                break

            if time.time() - start_time > timeout:
                common.print_error("Timeout occurred while waiting for gripper action to finish.")
                self.left_gripper_finished = True
                self.right_gripper_finished = True
                break

            time.sleep(0.01)

    def wait_for_left_gripper_action_finish(self, timeout=6):
        start_time = time.time()

        while rclpy.ok():
            if self.left_gripper_finished:
                break

            if time.time() - start_time > timeout:
                common.print_error("Timeout occurred while waiting for left gripper action to finish.")
                self.left_gripper_finished = True
                break

            time.sleep(0.01)

    def wait_for_right_gripper_action_finish(self, timeout=6):
        start_time = time.time()

        while rclpy.ok():
            if self.right_gripper_finished:
                break

            if time.time() - start_time > timeout:
                common.print_error("Timeout occurred while waiting for right gripper action to finish.")
                self.right_gripper_finished = True
                break

            time.sleep(0.01)

    def _publish_arm_action(self, arm_id, action, stamp):
        assert arm_id in ["left", "right"]
        if "joint" in self.configs["action_type"]:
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
            self.arm_joint_state_publishers[arm_id].publish(arm_cmd_msg)
        elif "ee_pose" in self.configs["action_type"]:
            """
            Converts a 9D pose representation back into a ROS2 PoseStamped message.
            :param ee_pose_9d: 9D pose as a numpy array with the format:
                               [x, y, z, r11, r12, r21, r22, r31, r32]
            :param frame_id: Frame ID for the PoseStamped message (default: "world").
            :param timestamp: Optional ROS2 time for the header (default: None).
            :return: PoseStamped message.
            """
            ee_pose_cmd_msg = PoseStamped()
            ee_pose_cmd_msg.header.stamp = stamp
            ee_pose_cmd_msg.header.frame_id = "base_link"
            ee_pose_cmd_msg.pose.position.x = action[0]
            ee_pose_cmd_msg.pose.position.y = action[1]
            ee_pose_cmd_msg.pose.position.z = action[2]
            r11, r12 = action[3], action[4]
            r21, r22 = action[5], action[6]
            r31, r32 = action[7], action[8]
            col1 = np.array([r11, r21, r31])  # First column
            col2 = np.array([r12, r22, r32])  # Second column
            col1 = col1 / np.linalg.norm(col1)
            col2_proj = col2 - np.dot(col1, col2) * col1
            col2 = col2_proj / np.linalg.norm(col2_proj)
            col3 = np.cross(col1, col2)
            col3 = col3 / np.linalg.norm(col3)  # Normalize to unit vector
            rotation_matrix = np.column_stack((col1, col2, col3))
            quaternion = R.from_matrix(rotation_matrix).as_quat()
            ee_pose_cmd_msg.pose.orientation.x = quaternion[0]
            ee_pose_cmd_msg.pose.orientation.y = quaternion[1]
            ee_pose_cmd_msg.pose.orientation.z = quaternion[2]
            ee_pose_cmd_msg.pose.orientation.w = quaternion[3]
            self.arm_ee_pose_state_publishers[arm_id].publish(ee_pose_cmd_msg)

    def _publish_arm_wrench(self, arm_id, wrench, stamp):
        assert arm_id in ["left", "right"]
        arm_wrench_msg = WrenchStamped()
        arm_wrench_msg.header.stamp = stamp
        arm_wrench_msg.header.frame_id = arm_id + "_hand_tcp"
        arm_wrench_msg.wrench.force.x = wrench[0]
        arm_wrench_msg.wrench.force.y = wrench[1]
        arm_wrench_msg.wrench.force.z = wrench[2]
        arm_wrench_msg.wrench.torque.x = wrench[3]
        arm_wrench_msg.wrench.torque.y = wrench[4]
        arm_wrench_msg.wrench.torque.z = wrench[5]
        self.arm_ee_wrench_state_publishers[arm_id].publish(arm_wrench_msg)

    def call_arm_action_client(self, arm_id, goal, goal_type):
        assert arm_id in ["left", "right"]

        goal_object = ExecuteJointPositions.Goal
        assert goal_type in [goal_object.ABSOLUTE, goal_object.RELATIVE, goal_object.HOME]

        goal_msg = goal_object()
        goal_msg.goal_type = goal_type
        goal_msg.goal_positions = goal

        future = self.arm_action_clients[arm_id].send_goal_async(goal_msg)
        future.add_done_callback(lambda f: self.arm_goal_response_callback(f, arm_id))

    def arm_goal_response_callback(self, future, arm_id):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for {arm_id} arm rejected")
            return

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(lambda f: self.arm_get_result_callback(f, arm_id))

    def arm_get_result_callback(self, future, arm_id):
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"{arm_id} arm action succeeded")
        else:
            self.get_logger().warning(f"{arm_id} arm action failed with status: {status}")
        if arm_id == "left":
            self.left_arm_finished = True
        else:
            self.right_arm_finished = True

    def call_gripper_action_client(self, gripper_id, control_str):
        assert gripper_id in ["left", "right"]
        assert control_str in ["open", "close"]
        goal_msg = Grasp.Goal()
        if control_str == "open":
            goal_msg.width = 0.08
        else:
            goal_msg.width = 0.0
        goal_msg.speed = 0.5
        goal_msg.force = 30.0
        goal_msg.epsilon.inner = 0.08
        goal_msg.epsilon.outer = 0.08
        future = self.gripper_action_clients[gripper_id].send_goal_async(goal_msg)
        future.add_done_callback(lambda f: self.gripper_goal_response_callback(f, gripper_id, control_str))

    def gripper_goal_response_callback(self, future, gripper_id, control_str):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for {gripper_id} gripper {control_str} rejected")
            return

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(lambda f: self.gripper_get_result_callback(f, gripper_id, control_str))

    def gripper_get_result_callback(self, future, gripper_id, control_str):
        status = future.result().status

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"{gripper_id} gripper {control_str} succeeded")
        else:
            self.get_logger().warning(f"{gripper_id} gripper {control_str} failed with status: {status}")
            self.call_gripper_action_client(gripper_id, control_str)

        if gripper_id == "left":
            if control_str == "open":
                self.is_left_gripper_open = True
            else:
                self.is_left_gripper_open = False
            self.left_gripper_finished = True
        else:
            if control_str == "open":
                self.is_right_gripper_open = True
            else:
                self.is_right_gripper_open = False
            self.right_gripper_finished = True

    def create_image_callback(self, topic):
        def callback(msg):
            self._image_callback(msg, topic)

        return callback

    def create_depth_image_callback(self, topic):
        def callback(msg):
            self._depth_image_callback(msg, topic)

        return callback

    def create_joint_state_callback(self, topic):
        def callback(msg):
            self._joint_state_callback(msg, topic)

        return callback

    def create_ee_pose_callback(self, topic):
        def callback(msg):
            self._ee_pose_callback(msg, topic)

        return callback

    def create_ee_wrench_callback(self, topic):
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
        self.ee_pose_observations[topic] = np.array(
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

    def _ee_wrench_callback(self, msg, topic):
        msg = WrenchStamped()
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

    def clear_image_observation(self):
        for k in self.image_observations.keys():
            self.image_observations[k] = None

    def get_observation(self):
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
            for m in self.configs["point_clouds_sequence"]:
                for k, v in self.point_cloud_topic_keys.items():
                    if m == v:
                        observation[v] = self.point_cloud_observations[k]

        if self.configs["debug"] and self.configs["show_image"]:
            cv2.imshow("Image", observation[self.configs["camera_sequence"][0]])
            cv2.waitKey()

        return observation
