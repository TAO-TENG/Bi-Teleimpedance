import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Header
from typing import Dict
from rclpy.executors import MultiThreadedExecutor
import time
from scipy.spatial.transform import Rotation

class RoboticArmAgent(Node):
    def __init__(
        self,
        arm_code: str = "",
        have_gripper: bool = False,
        gripper_type: str = ""):
        super().__init__('robotic_arm_agent_' + arm_code)
        self.arm_code = arm_code
        # Initialize member variables
        self.joint_positions = None
        self.joint_velocities = None
        self.end_effector_position = None
        self.end_effector_AngleVector = None
        self.end_effector_quat = None
        self.end_effector_pose = None
        self.have_gripper = have_gripper
        self.gripper_type = gripper_type
        self.gripper_position = None
        self.joint_names = [self.arm_code + "_joint1", self.arm_code + "_joint2",
                         self.arm_code + "_joint3", self.arm_code + "_joint4",
                         self.arm_code + "_joint5", self.arm_code + "_joint6",
                         self.arm_code + "_joint7"]
        self.pub_num = 0
        self.time_stamp = None
        self.gripper_time_stamp = None

        # ROS2 Subscribers
        self.joint_state_sub = self.create_subscription(JointState, '/'+arm_code+'/control_interface/joint_states', lambda msg: self.joint_state_callback(msg), 10)
        self.end_effector_pose_sub = self.create_subscription(PoseStamped, '/'+arm_code+'/control_interface/pose', lambda msg: self.end_effector_pose_callback(msg), 10)

        # ROS2 Publishers
        self.joint_command_pub = self.create_publisher(JointState, '/'+arm_code+'/control_interface/joint_commands', 10)
        # self.end_effector_command_pub = self.create_publisher(JointState, '/'+arm_code+'/end_effector_command', 10)

        # Initialize gripper topic subscriber if gripper is present
        if have_gripper:
            assert gripper_type in ["franka_gripper"], "Gripper type must be franka_gripper"
            if gripper_type == "franka_gripper":
                self.num_dofs = 8
                self.gripper_sub = self.create_subscription(JointState, '/' + arm_code + '/franka_gripper_interface/'+"joint_states",
                                                            lambda msg: self.gripper_callback(msg), 10)
            else:
                self.num_dofs = 7

    def get_num_dofs(self) -> int:
        return self.num_dofs

    def get_joint_positions(self) -> np.ndarray:
        if self.joint_positions is not None:
            return self.joint_positions
        else:
            print("Joint_positions of {} is None.".format(self.arm_code))

    def get_joint_velocities(self) -> np.ndarray:
        if self.joint_velocities is not None:
            return self.joint_velocities
        else:
            print("Joint_velocities of {} is None.".format(self.arm_code))

    def get_end_effector_pose_AngleVector(self) -> np.ndarray:
        if self.end_effector_position is not None and self.end_effector_AngleVector is not None:
            return np.concatenate([self.end_effector_position, self.end_effector_AngleVector])
        else:
            print("End_effector_position or end_effector_AngleVector of {} is None".format(self.arm_code))

    def get_end_effector_pose_quat(self) -> np.ndarray:
        if self.end_effector_position is not None and self.end_effector_quat is not None:
            return np.concatenate([self.end_effector_position, self.end_effector_quat])
        else:
            print("End_effector_position or end_effector_quat of {} is None.".format(self.arm_code))

    def get_gripper_position(self) -> np.ndarray:
        if self.gripper_position is not None:
            return self.gripper_position
        else:
            print("The gripper position of {} is none.".format(self.arm_code))

    def joint_state_callback(self, msg):
        self.joint_positions = np.array(msg.position)
        self.joint_velocities = np.array(msg.velocity)
        self.time_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # print(f"Received joint_state {self.joint_positions} and {self.joint_velocities}.")

    def end_effector_pose_callback(self, msg):
        self.end_effector_position = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.end_effector_quat = np.array([msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w])
        self.end_effector_AngleVector = np.array(Rotation.from_quat(self.end_effector_quat).as_rotvec())
        self.end_effector_pose = np.concatenate([self.end_effector_position, self.end_effector_AngleVector])
        # print(f"Received eef_position {self.end_effector_position}.")
        # print(f"Received eef_orientation {self.end_effector_orientation}.")
        # print(f"Received eef_pose {self.end_effector_pose}.")

    def gripper_callback(self, msg):
        gripper_state = msg.position
        self.gripper_position = np.array(gripper_state[0])
        self.gripper_time_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # print(f"Received gripper_state {self.gripper_position}.")

    def is_ready(self) -> bool:
        if self.have_gripper:
            if self.gripper_position is None:
                print(f"\nThe {self.arm_code} gripper is not ready.")
                return False
            else:
                if self.joint_positions is None or self.joint_velocities is None or self.end_effector_position is None or self.end_effector_AngleVector is None:
                    print(f"\n{self.arm_code} is not ready.")
                    return False
                else:
                    return True
        else:
            if self.joint_positions is None or self.joint_velocities is None or self.end_effector_position is None or self.end_effector_AngleVector is None:
                print(f"\n{self.arm_code} is not ready yet.")
                return False
            else:
                return True

    def send_joint_command(self, command):
        joint_command_msg = JointState()
        joint_command_msg.header.stamp = self.get_clock().now().to_msg()
        joint_command_msg.name = self.joint_names
        joint_command_msg.position = command
        joint_command_msg.velocity = [0.0] * len(command)
        joint_command_msg.effort = [0.0] * len(command)
        self.joint_command_pub.publish(joint_command_msg)
        self.get_logger().info('Publishing JointState: "%s"' % joint_command_msg)
        self.pub_num += 1

    # def send_end_effector_command(self, pose):
    #     self.end_effector_command_pub.publish(pose)

    def get_obs(self) -> Dict[str, np.ndarray]:
        """Get observation from the robotic arm.

        Returns:
            obs: Observation from the robotic arm.
        """
        # If using gripper, add gripper_position to joint_positions.
        if self.is_ready():
            if self.have_gripper and self.gripper_type == "franka_gripper":
                joint_positions_with_gripper = np.append(self.get_joint_positions(), self.get_gripper_position())
            else:
                joint_positions_with_gripper = self.get_joint_positions()
            observations = {
                "joint_positions": joint_positions_with_gripper,
                "joint_velocities": self.joint_velocities,
                "ee_pos_quat": self.end_effector_pose,
                "gripper_position": self.gripper_position  # In fact this key-value is not used.
            }
            return observations
        else:
            return {}

def print_cur_state(agent):
    while rclpy.ok():
        if agent.is_ready():
            # print(f"Joint_positions: {agent.joint_positions}" )
            # print(f"Joint_velocities: {agent.joint_velocities}")
            # print(f"End_effector_pose: {agent.end_effector_pose}")
            # print(f"Gripper_position: {agent.gripper_position}")
            print(agent.get_obs()["joint_positions"])

class DualArmFranka:
    def __init__(
        self,
        robot_l: RoboticArmAgent,
        robot_r: RoboticArmAgent):

        self.robot_l = robot_l
        self.robot_r = robot_r

    def get_observations(self) -> Dict[str, np.ndarray]:
        """Get observation from the dual_arm_agent.

        Returns:
            obs: A dictionary from the dual_arm_agent that contains the
            joint_state/eef_pose/gripper_state of dual arm.
        """
        if self.robot_l.is_ready() and self.robot_r.is_ready():
            l_obs = self.robot_l.get_obs()
            r_obs = self.robot_r.get_obs()
            assert l_obs.keys() == r_obs.keys(), "The observation dictionaries from the left and right arms should have the same keys"
            return_obs = {}
            for k in l_obs.keys():
                try:
                    if k == "gripper_position":
                        return_obs[k] = np.array([l_obs[k], r_obs[k]])
                    else:
                        return_obs[k] = np.concatenate([l_obs[k], r_obs[k]])
                except Exception as e:
                    print(e)
                    print(k)
                    print(l_obs[k])
                    print(r_obs[k])
                    raise RuntimeError()
            return return_obs

    def get_actions(self) -> np.ndarray:
        """Get joint_positions and gripper_states from the dual arm agent.

        Returns:
            obs: a numpy array from the dual arm agent that contains the
            joint_position/gripper_state of dual arm.
        """
        if self.get_num_dofs() == 16:
            left_arm_action = np.append(self.robot_l.get_joint_positions(), self.robot_l.get_gripper_position())
            right_arm_action = np.append(self.robot_r.get_joint_positions(), self.robot_r.get_gripper_position())
        else:
            left_arm_action = self.robot_l.get_joint_positions()
            right_arm_action = self.robot_r.get_joint_positions()
        return np.concatenate([left_arm_action, right_arm_action])

    def get_num_dofs(self) -> int:
        return self.robot_l.get_num_dofs() + self.robot_r.get_num_dofs()

    def get_joint_state(self) -> np.ndarray:
        return np.concatenate([self.robot_l.get_joint_positions(), self.robot_r.get_joint_positions()])

    def is_ready(self) -> bool:
        return self.robot_l.is_ready() and self.robot_r.is_ready()

    def pub_dual_arm_joint_cmd(self, action: np.ndarray):
        self.robot_l.send_joint_command(list(map(float,action[:7])))
        self.robot_r.send_joint_command(list(map(float,action[8:15])))

def dual_arm_agent_test(agent):
    if agent.is_ready():
        obs = agent.get_observations()
        print(agent.get_actions())
        for k in obs.keys():
            print(k)
            print(obs[k])


class PedalStatusSubscriber(Node):
    def __init__(self):
        super().__init__('pedal_status_subscriber')
        self.pedal_state = None  # 初始化踏板状态为未按下
        self.subscription = self.create_subscription(
            Header,
            '/recording_status',  # 替换为实际的ROS2话题名称
            lambda msg: self.pedal_status_callback(msg),
            10)
        self.ready = False

    def pedal_status_callback(self, msg):
        self.ready = True
        # 回调函数，处理接收到的踏板状态消息
        if msg.frame_id == "start":
            self.pedal_state = 1 # 开始采集
        elif msg.frame_id == "stop":
            self.pedal_state = 0 # 停止采集


def main(args=None):
    rclpy.init(args=args)
    left_arm_agent = RoboticArmAgent('left_arm',have_gripper=True, gripper_type="franka_gripper")  # Initialize the agent for the left arm
    right_arm_agent = RoboticArmAgent('right_arm', have_gripper=True,gripper_type="franka_gripper")  # Initialize the agent for the right arm
    # pedal_status_subscriber = PedalStatusSubscriber()
    executor = MultiThreadedExecutor()
    executor.add_node(left_arm_agent)
    executor.add_node(right_arm_agent)
    dual_arm_agent = DualArmFranka(left_arm_agent, right_arm_agent)
    # executor.add_node(pedal_status_subscriber)
    while rclpy.ok():
        executor.spin_once()
        dual_arm_agent_test(dual_arm_agent)
        # print(pedal_status_subscriber.ready)
        time.sleep(0.033)
    executor.shutdown()
    left_arm_agent.destroy_node()
    right_arm_agent.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()