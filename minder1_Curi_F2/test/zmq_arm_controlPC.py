#!/usr/bin/env python3
import zmq
import json
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
import yaml
import traceback
import datetime
import threading
import sys
import os
import signal
import time
import subprocess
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

class ZMQToControl:
    def __init__(self):
        self.yaml_config = {}
        current_dir = os.path.dirname(os.path.abspath(__file__))
        # Go up one directory and then into config
        yaml_file = os.path.join(current_dir, os.pardir, 'config', 'topic_zmq_arm_control.yaml')
        # Normalize the path (removes any '..' and makes it absolute)
        yaml_file = os.path.normpath(yaml_file)
        self.load_yaml_config(yaml_file)
        print(f"self.yaml_config = {self.yaml_config}")

        self.zmq_sub_address = self.yaml_config["zmq_bind_address"]

        self.arm_interface = {}
        self.create_arm_interface()
        # 初始化 ZMQ 订阅端
        self.zmq_context = zmq.Context()
        self.zmq_socket = self.zmq_context.socket(zmq.SUB)
        self.zmq_socket.setsockopt_string(zmq.SUBSCRIBE, "")
        self.zmq_socket.connect(self.zmq_sub_address)

        # 建议设置接收超时，避免关闭阻塞
        self.zmq_socket.RCVTIMEO = 10
        self.zmq_socket.LINGER = 0

        self.stop_flag = False

    def create_arm_interface(self):
        for topic_info in self.yaml_config["zmq_topic_list"]:
            topic_name = topic_info["zmq_topic_name"]
            if "left" in topic_name and "right" not in topic_name:
                # set to initial position
                self.arm_interface["left_arm"] = ...
            elif "right" in topic_name and "left" not in topic_name:
                # set to initial position
                self.arm_interface["right_arm"] = ...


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

    def spin(self):
        while not self.stop_flag:
            try:
                # 非阻塞/带超时接收
                try:
                    msg_str = self.zmq_socket.recv_string(flags=0)  # RCVTIMEO 生效
                except zmq.Again:
                    continue

                # 解析 JSON
                try:
                    payload = json.loads(msg_str)
                except Exception as e:
                    print(f"An error occurred: {e}")
                    continue

                zmq_topic_name = payload.get("zmq_topic_name")
                data = payload.get("data")

                if zmq_topic_name is None or data is None:
                    print(f"Missing fields (zmq_topic_name or data). payload=%s", str(payload)[:200])
                    continue

                msg = self.get_pose(data, data["ros_topic_type"])

                if msg is None:
                    print("Failed to format message for topic=%s type=%s", data["ros_topic_name"], data["ros_topic_type"])
                    continue
                self.calculate_tof(data)
                #TODO: 增加运动执行代码

            except Exception as e:
                print("Main loop error: %s\n%s", e, traceback.format_exc())

        print("Exiting spin loop")

    def get_pose(self, data, ros_type_str):
        if ros_type_str == "PoseStamped":
            msg = PoseStamped()
            pose_data = data.get("pose", {})
            pos = pose_data.get("position", {})
            ori = pose_data.get("orientation", {})
            msg.pose = Pose(
                position=Point(
                    x=pos.get("x", 0.0),
                    y=pos.get("y", 0.0),
                    z=pos.get("z", 0.0),
                ),
                orientation=Quaternion(
                    x=ori.get("x", 0.0),
                    y=ori.get("y", 0.0),
                    z=ori.get("z", 0.0),
                    w=ori.get("w", 1.0),
                ),
            )
            return msg
        else:
            print(f"Topic type {ros_type_str} is incorrect.")
        # 未支持类型
        return None

    # def format_ros_msg(self, data, ros_type_str):
    #         if ros_type_str == "String":
    #             # data 可能是 {"data": "..."} 或直接是字符串；这里两者兼容
    #             if isinstance(data, dict) and "data" in data:
    #                 return String(data=data["data"])
    #             elif isinstance(data, str):
    #                 return String(data=data)
    #             else:
    #                 # 兜底
    #                 return String(data=json.dumps(data, ensure_ascii=False))
    #
    #         if ros_type_str == "JointState":
    #             msg = JointState()
    #             msg.name = data.get("name", [])
    #             msg.position = data.get("position", [])
    #             msg.velocity = data.get("velocity", [])
    #             msg.effort = data.get("effort", [])
    #             return msg
    #
    #         if ros_type_str == "PoseStamped":
    #             msg = PoseStamped()
    #             pose_data = data.get("pose", {})
    #             pos = pose_data.get("position", {})
    #             ori = pose_data.get("orientation", {})
    #             msg.pose = Pose(
    #                 position=Point(
    #                     x=pos.get("x", 0.0),
    #                     y=pos.get("y", 0.0),
    #                     z=pos.get("z", 0.0),
    #                 ),
    #                 orientation=Quaternion(
    #                     x=ori.get("x", 0.0),
    #                     y=ori.get("y", 0.0),
    #                     z=ori.get("z", 0.0),
    #                     w=ori.get("w", 1.0),
    #                 ),
    #             )
    #             return msg
    #
    #         # 未支持类型
    #         return None

    def calculate_tof(self, data):
        try:
            sec = data['header']['stamp']['sec']
            nsec = data['header']['stamp'].get('nanosec', data['header']['stamp'].get('nsec', 0))
            dt = datetime.datetime.fromtimestamp(sec + nsec * 1e-9)
            time_difference = datetime.datetime.now() - dt
            print("ToF: %s", time_difference)
        except Exception:
            # 如果没有 header，静默跳过
            pass


    def close(self):
        try:
            self.stop_flag = True
            self.sub.close(0)
            self.context.term()
        except Exception as e:
            print("close error: %s", e)


def main():

    bridge = ZMQToControl()
    shutdown_event = threading.Event()

    def signal_handler(sig, frame):
        print("Signal received, shutting down...")
        shutdown_event.set()
        bridge.close()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # 后台线程跑 spin
    thread = threading.Thread(target=bridge.spin, daemon=True)
    thread.start()

    try:
        while not shutdown_event.is_set():
            time.sleep(0.01)
    finally:
        bridge.close()

if __name__ == "__main__":
    # 启动 roslaunch
    roslaunch_process = launch_roslaunch()
    rospy.init_node('curi_control_node')
    signal.signal(signal.SIGINT, signal_handler)
    time.sleep(1)

    curi = Python_CURI_Control(0, [])
    curi.start()
    time.sleep(1)

    initial_robot_left_pose_matrix = ...
    initial_robot_right_pose_matrix = ...
    curi.set_tcp_moveL(initial_robot_left_pose_matrix, initial_robot_right_pose_matrix)
    main()
