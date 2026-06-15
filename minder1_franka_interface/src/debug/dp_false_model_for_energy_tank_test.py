# This module is used to mock as the Diffusion policy module for publishing the desired wrench and pose
import rclpy
import rclpy.qos as qos
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from geometry_msgs.msg import PoseStamped, WrenchStamped, Vector3
from torch.ao.quantization.backend_config.onednn import observation_type
from rclpy.executors import MultiThreadedExecutor
import numpy as np
# 需要开启笛卡尔阻抗控制模式才能测试
# 支持左臂/右臂/双臂测试模式，需要在main函数中修改DpFalseModule参数

class DpFalseModule(Node):
    def __init__(self, arm_id):
        super().__init__("false_dp_module")
        assert arm_id in ["left", "right", "dual"]
        self.arm_id = arm_id
        self.topics_for_pub = {}
        self.topics_for_sub = {}
        self.observations = {}
        # Initialize the topics for publication and subscription
        if arm_id == "left":
            self.topics_for_pub ={
                "/left_arm/control_interface/external_pose_commands": PoseStamped,
                "/left_arm/control_interface/desired_wrench_commands":WrenchStamped,
                "/reliability_result": Vector3,
            }
            self.topics_for_sub ={
                "left_arm/control_interface/pose": PoseStamped,
            }
        elif arm_id == "right":
            self.topics_for_pub ={
                "/right_arm/control_interface/external_pose_commands": PoseStamped,
                "/right_arm/control_interface/desired_wrench_commands":WrenchStamped,
                "/reliability_result": Vector3,
            }
            self.topics_for_sub = {
                "right_arm/control_interface/pose": PoseStamped,
            }
        elif arm_id == "dual":
            self.topics_for_pub ={
                "/left_arm/control_interface/external_pose_commands": PoseStamped,
                "/left_arm/control_interface/desired_wrench_commands": WrenchStamped,
                "/right_arm/control_interface/external_pose_commands": PoseStamped,
                "/right_arm/control_interface/desired_wrench_commands":WrenchStamped,
                "/reliability_result": Vector3,
            }
            self.topics_for_sub = {
                "right_arm/control_interface/pose": PoseStamped,
                "left_arm/control_interface/pose": PoseStamped,
            }

        # create call back group
        self._pub_callback_group = MutuallyExclusiveCallbackGroup()
        self._sub_callback_groups = {}
        for k in {*self.topics_for_sub}:
            self._sub_callback_groups[k] = MutuallyExclusiveCallbackGroup()
        qos_profile = rclpy.qos.QoSProfile(
            depth=5, history=qos.QoSHistoryPolicy.KEEP_LAST, reliability=qos.ReliabilityPolicy.RELIABLE
        )

        # create subscribers
        self._pose_state_subscribers = []
        for k, v in self.topics_for_sub.items():
            subscriber = self.create_subscription(
                v, k, self.create_sub_callback(k), qos_profile, callback_group=self._sub_callback_groups[k]
            )
            self.observations[k] = 0
            self._pose_state_subscribers.append(subscriber)
        # create publishers
        self.pose_publishers = {}
        self.desired_wrench_publishers = {}
        self.reliability_publishers = {}
        for k, v in self.topics_for_pub.items():
            publisher = self.create_publisher(v, k, 10)
            if v == PoseStamped:
                self.pose_publishers[k] = publisher
            elif v == WrenchStamped:
                self.desired_wrench_publishers[k] = publisher
            elif v == Vector3:
                self.reliability_publishers[k] = publisher

        self._act_timer = self.create_timer(0.01, self.act_callback, callback_group=self._pub_callback_group)
        self.count = 0
        self.sign = 1

    def check_observation_available(self):
        for k, v in self.topics_for_sub.items():
            if self.observations[k] == 0:
                return False
        return True

    def act_callback(self):
        if not self.check_observation_available():
            self.get_logger().info("Observation not ready ...")
            return

        stamp = self.get_clock().now().to_msg()
        for k, v in self.topics_for_pub.items():
            if v == PoseStamped:
                pose_msg = PoseStamped()
                pose_msg.header.stamp = stamp
                pose_msg.header.frame_id = "base_link"
                pose_msg.pose.position.x = 0.7756194402447373
                pose_msg.pose.position.y = -0.3888327428012426
                # pose_msg.pose.position.z =  0.26013217177552664
                pose_msg.pose.position.z =  0.26013217177552664 + 0.002 * self.count
                self.count = self.count + self.sign
                if(self.count > 125):
                    self.sign = -1
                elif self.count < 0:
                    self.sign = 1

                pose_msg.pose.orientation.x = 0.5004743759120983
                pose_msg.pose.orientation.y = 0.84374225353682
                pose_msg.pose.orientation.z = 0.020655610708278864
                pose_msg.pose.orientation.w = -0.19286716369149534
                if "right" in k:
                    topic = "/right_arm/control_interface/external_pose_commands"
                elif "left" in k:
                    topic = "/left_arm/control_interface/external_pose_commands"
                self.pose_publishers[topic].publish(pose_msg)
            if v == WrenchStamped:
                wrench_msg = WrenchStamped()
                wrench_msg.header.stamp = stamp
                wrench_msg.wrench.force.x = 0.0
                wrench_msg.wrench.force.y = 0.0
                wrench_msg.wrench.force.z = 0.0
                wrench_msg.wrench.torque.x = 0.0
                wrench_msg.wrench.torque.y = 0.0
                wrench_msg.wrench.torque.z = 0.0
                force = np.array([
                    wrench_msg.wrench.force.x,
                    wrench_msg.wrench.force.y,
                    wrench_msg.wrench.force.z,
                ])
                torque = np.array([
                    wrench_msg.wrench.torque.x,
                    wrench_msg.wrench.torque.y,
                    wrench_msg.wrench.torque.z,
                ])
                if "left" in k:
                    _, r_base_to_o = self._get_rotation_matrix_base_to_o("left")
                elif "right" in k:
                    _, r_base_to_o = self._get_rotation_matrix_base_to_o("right")
                else:
                    raise ValueError("The wrench topic is wrong.")
                force = r_base_to_o @ force
                torque = r_base_to_o @ torque
                wrench_msg.wrench.force.x = float(force[0])
                wrench_msg.wrench.force.y = float(force[1])
                wrench_msg.wrench.force.z = float(force[2])
                wrench_msg.wrench.torque.x = float(torque[0])
                wrench_msg.wrench.torque.y = float(torque[1])
                wrench_msg.wrench.torque.z = float(torque[2])
                self.desired_wrench_publishers[k].publish(wrench_msg)
            if v == Vector3:
                reliability_msg = Vector3()
                reliability_msg.x = 0.0
                self.reliability_publishers[k].publish(reliability_msg)

    def create_sub_callback(self, topic):
        def callback(msg):
            self._ee_pose_callback(msg, topic)
        return callback

    def _ee_pose_callback(self, msg, topic):
        self.observations[topic] = msg
        # self.observations[topic].pose.position.y = self.observations[topic].pose.position.y-0.001


    def _get_rotation_matrix_base_to_o(self, arm_id):
        if arm_id == "left":
            x= -1.3685242
            y = 0.91321796
            z = -0.61683434
        elif arm_id == "right":
            x =1.3685242
            y=0.91321796
            z = 0.61683434
        else:
            return False

        Rx = np.array([
            [1, 0, 0],
            [0, np.cos(x), -np.sin(x)],
            [0, np.sin(x), np.cos(x)]
        ])

        Ry = np.array([
            [np.cos(y), 0, np.sin(y)],
            [0, 1, 0],
            [-np.sin(y), 0, np.cos(y)]
        ])

        Rz = np.array([
            [np.cos(z), -np.sin(z), 0],
            [np.sin(z), np.cos(z), 0],
            [0, 0, 1]
        ])

        R = Rz @ Ry @ Rx
        return R, R.T

def main(args=None):
    rclpy.init(args=None)
    # If num_threads is not given, all threads the cpu can provide will be used
    executor = MultiThreadedExecutor()
    false_dp = DpFalseModule("right")
    executor.add_node(false_dp)
    executor.spin()
    false_dp.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
