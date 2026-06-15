#!/usr/bin/env python3
import numpy as np
import zmq
import json
# from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
import yaml
import traceback
import datetime
import threading
import sys
import os
import signal
import time
import subprocess
from mqtt_interface import MQTTInterface
import rospy

# 获取 ROS 工作空间的路径
workspace_path = '/home/clover/catkin_ws'

# 添加编译后的库路径
sys.path.append(os.path.join(workspace_path, 'devel', 'lib'))
from libpython_curi_dual_arm_ic import Python_CURI_Control

def launch_roslaunch():
    launch_file = "~/catkin_ws/src/curi_whole_body_interface/launch/python_curi_dual_arm_ic_qbhand.launch"  # 替换为你的 launch 文件路径
    # 启动 roslaunch
    command = f"roslaunch {launch_file}"
    return subprocess.Popen(command, shell=True)

def signal_handler(sig, frame):
    print('Python shutdown signal received...')
    rospy.signal_shutdown("shutdown by manual")  # 标记节点为关闭
    # 终止 roslaunch_process
    if 'roslaunch_process' in locals():
        print('Shutdown roslaunch process.')
        roslaunch_process.terminate()
        roslaunch_process.wait()  # 等待进程终止
    print('Python shutdown.')
    sys.exit(0)

class MQTTToControl:
    def __init__(self, curi_interface, left_start_pose, right_start_pose):
        self.yaml_config = {}
        current_dir = os.path.dirname(os.path.abspath(__file__))
        # Go up one directory and then into config
        yaml_file = os.path.join(current_dir, os.pardir, 'config', 'topic_mqtt_arm_control.yaml')
        # Normalize the path (removes any '..' and makes it absolute)
        yaml_file = os.path.normpath(yaml_file)
        self.load_yaml_config(yaml_file)
        print(f"self.yaml_config = {self.yaml_config}")

        self.ros_type_list= []
        self.mqtt_topic_list = []
        for item in self.yaml_config["mqtt_to_ros_translation"]:
            self.ros_type_list.append(item["ros_topic_type"])
            self.mqtt_topic_list.append(item["mqtt_topic_name"])

        # 初始化 MQQQ 订阅端
        self.mqtt_interface = MQTTInterface(self.yaml_config)
        self.setup_mqtt_subscription_callback()
        self.mqtt_interface.connect_mqtt()
        self.mqtt_interface.mqtt_loop_start()

        self.curi_interface = curi_interface
        self.last_left_pose = left_start_pose
        self.last_right_pose = right_start_pose

        self.main_execution_thread_stop_flag = False

    def load_yaml_config(self, yaml_file):
        if not os.path.exists(yaml_file):
            raise FileNotFoundError(f"{yaml_file} does not exist")
        new_dict = self.load_yaml(yaml_file)
        # self.yaml_config = self.yaml_config | new_dict
        self.yaml_config = {**self.yaml_config, **new_dict}

    @staticmethod
    def load_yaml(yaml_path):
        with open(yaml_path, "r") as stream:
            data = yaml.load(stream, yaml.FullLoader)
        return data

    def setup_mqtt_subscription_callback(self):

        def custom_on_message(client, userdata, msg):
            data = msg.payload.decode()
            json_data = json.loads(data)
            mqtt_topic_name = msg.topic

            self.mqtt_topic_callback(json_data, mqtt_topic_name)

        self.mqtt_interface.mqtt_client.on_message = custom_on_message

    def mqtt_topic_callback(self, data, mqtt_topic_name):
        ros_topic_type = data['ros_topic_type']
        ros_topic_data = data['ros_topic_data']
        assert mqtt_topic_name in self.mqtt_topic_list and ros_topic_type in self.ros_type_list

        if ros_topic_type == "PoseStamped":
            if "left" in mqtt_topic_name and "right" not in mqtt_topic_name:
                self.last_left_pose = self.get_pose(ros_topic_data)
            elif "right" in mqtt_topic_name and "left" not in mqtt_topic_name:
                self.last_right_pose = self.get_pose(ros_topic_data)
            self.curi_interface.set_tcp_servo(self.last_left_pose, self.last_right_pose)
        else:
            print(f"Failed to translate {mqtt_topic_name} for ros_topic_type {ros_topic_type}, skipping")

    def get_pose(self, data):
        pose_data = data.get("pose", {})
        pos = pose_data.get("position", {})
        ori = pose_data.get("orientation", {})
        position = np.array([pos.get("x"), pos.get("y"), pos.get("z")], dtype=float)
        quat = np.array([ori.get("x"), ori.get("y"), ori.get("z"), ori.get("w")], dtype=float)
        # Transformation matrix from ee to flange
        ee_to_f = np.eye(4, dtype=float)
        ee_to_f[:3, 3] = [0.0, 0.0, 0.07]
        # Transformation matrix from flange to torso
        f_to_torso = pose_to_homogeneous(position, quat)

        e_to_torso = f_to_torso @ ee_to_f

        return e_to_torso

    def main_execution(self):
        node_ready = False
        while not self.main_execution_thread_stop_flag:
            if not node_ready:
                node_ready = True
                print("------- Main Thread Initiated! -------")
            time.sleep(1 / float(self.yaml_config["main_node_rate"]))
        self.close()

    def close(self):
        try:
            self.main_execution_thread_stop_flag = True
        except Exception as e:
            print("close error: %s", e)

def quat_xyzw_to_rotmat(q):
    x, y, z, w = q
    # 归一化，避免数值误差
    n = np.linalg.norm(q)
    if n == 0:
        raise ValueError("Quaternion has zero norm")
    x, y, z, w = x/n, y/n, z/n, w/n

    # 根据 xyzw 的公式构造旋转矩阵
    xx, yy, zz = x*x, y*y, z*z
    xy, xz, yz = x*y, x*z, y*z
    wx, wy, wz = w*x, w*y, w*z

    R = np.array([
        [1 - 2*(yy + zz),     2*(xy - wz),         2*(xz + wy)],
        [2*(xy + wz),         1 - 2*(xx + zz),     2*(yz - wx)],
        [2*(xz - wy),         2*(yz + wx),         1 - 2*(xx + yy)]
    ], dtype=float)
    return R

def pose_to_homogeneous(position, quat_xyzw):
    R = quat_xyzw_to_rotmat(quat_xyzw)
    T = np.eye(4, dtype=float)
    T[:3, :3] = R
    T[:3, 3] = position
    return T

def teleoperation_loop(curi_interface, left_start_pose, right_start_pose):

    mqtt_control_interface = MQTTToControl(curi_interface, left_start_pose, right_start_pose)

    def signal_handler(sig, frame):
        print("Signal received, shutting down...")
        mqtt_control_interface.close()
        rclpy.try_shutdown()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    try:
        mqtt_control_interface.main_execution()
        while rclpy.ok():
            time.sleep(1)
    finally:
        mqtt_control_interface.close()
        rclpy.try_shutdown()

if __name__ == "__main__":
    # 启动 roslaunch
    roslaunch_process = launch_roslaunch()
    rospy.init_node('teleoperation_node')
    signal.signal(signal.SIGINT, signal_handler)
    time.sleep(1)

    curi = Python_CURI_Control(0, [])
    curi.start()
    time.sleep(1)

    # Define the initial cartesian pose
    position_left = np.array([0.7931108423685714, 0.3171583096622619, -0.22396959769800867], dtype=float)
    position_right = np.array([0.8026784622028073, -0.3401756470070833, -0.2381322277302632], dtype=float)
    quat_left = np.array([0.9674050209772328, 0.0031535550036359394, -0.14103201591150877, 0.21030343281164457], dtype=float)
    quat_right = np.array([0.956045390970003, -0.03264945695589672, -0.15705757186725014, -0.24544678720739507], dtype=float)
    initial_robot_left_pose_matrix = pose_to_homogeneous(position_left, quat_left)
    initial_robot_right_pose_matrix = pose_to_homogeneous(position_right, quat_right)
    # Transformation matrix from ee to flange
    ee_to_f = np.eye(4, dtype=float)
    ee_to_f[:3, 3] = [0.0, 0.0, 0.07]
    # Transformation matrix from ee to torso
    initial_robot_left_pose_matrix = initial_robot_left_pose_matrix @ ee_to_f
    initial_robot_right_pose_matrix = initial_robot_right_pose_matrix @ ee_to_f
    # set the initial pose
    curi.set_tcp_moveL(initial_robot_left_pose_matrix, initial_robot_right_pose_matrix)

    teleoperation_loop(curi, initial_robot_left_pose_matrix, initial_robot_right_pose_matrix)
