#!/usr/bin/env python3
import signal
import threading
import rclpy
from rclpy.node import Node
import traceback

from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from std_msgs.msg import String, Header
from sensor_msgs.msg import JointState

from mqtt_interface import MQTTInterface

from rosidl_runtime_py.set_message import set_message_fields
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion, TwistStamped, Twist, Vector3
import os
import time
import datetime
import yaml
import json

class TopicRepublisher(Node):

    def __init__(self):
        super().__init__("y1_topic_receiver")

        self.yaml_config = {}
        current_dir = os.path.dirname(os.path.abspath(__file__))
        # Go up one directory and then into config
        yaml_file = os.path.join(current_dir, os.pardir, 'config', 'topic_receiver.yaml')
        # Normalize the path (removes any '..' and makes it absolute)
        yaml_file = os.path.normpath(yaml_file)
        self.load_yaml_config(yaml_file)
        print(f"self.yaml_config = {self.yaml_config}")

        self.MSG_TYPE_MAP = {
            'JointState': JointState,
            'String': String,
            'PoseStamped': PoseStamped,
            'TwistStamped': TwistStamped,
        }
        self.mqtt_to_ros_lookup_map = {item['mqtt_topic_name']: item['ros_topic_name'] for item in
                                       self.yaml_config["mqtt_to_ros_translation"]}
        print(f"self.mqtt_to_ros_lookup_map = {self.mqtt_to_ros_lookup_map}")

        self.topic_publishers = {}
        self.create_publishers(self.yaml_config["mqtt_to_ros_translation"])

        self.mqtt_interface = MQTTInterface(self.yaml_config)
        self.setup_mqtt_subscription_callback()
        self.mqtt_interface.connect_mqtt()
        self.mqtt_interface.mqtt_loop_start()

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

    def create_publishers(self, mqtt_to_ros_translation_dict):

        for topic_info in mqtt_to_ros_translation_dict:
            mqtt_topic_name = topic_info["mqtt_topic_name"]
            ros_topic_name = topic_info["ros_topic_name"]
            ros_topic_type_str = topic_info["ros_topic_type"]

            ros_topic_type = self.MSG_TYPE_MAP.get(ros_topic_type_str)

            if 'qos' not in topic_info.keys():
                qos = 10
            else:
                if topic_info['qos'] == 'BEST_EFFORT':
                    qos_profile = QoSProfile(depth=10)
                    qos_profile.reliability = QoSReliabilityPolicy.BEST_EFFORT
                    qos = qos_profile
                else:
                    raise KeyError(f"Unknown qos type '{topic_info['qos']}'.")

            self.topic_publishers[ros_topic_name] = self.create_publisher(ros_topic_type, ros_topic_name, qos)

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
        ros_topic_msg = self.format_ros_topic(ros_topic_data, ros_topic_type)

        if ros_topic_msg is None:
            print(f"Failed to translate {mqtt_topic_name} for ros_topic_type {ros_topic_type}, skipping")
            return

        ros_topic_name = self.mqtt_to_ros_lookup_map.get(mqtt_topic_name)
        print(f"publishing {ros_topic_name}")
        self.topic_publishers[ros_topic_name].publish(ros_topic_msg)


        self.calculate_ToF(ros_topic_data)

    def calculate_ToF(self, ros_topic_data):

        ### Compare the original topic sending time and re-publishing time
        timestamp_sec = ros_topic_data['header']['stamp']['sec']
        timestamp_nsec = ros_topic_data['header']['stamp']['nanosec']
        dt = datetime.datetime.fromtimestamp(timestamp_sec + timestamp_nsec * 1e-9)
        original_topic_sent_datetime = dt.strftime("%Y%m%d_%H%M%S.%f")

        topic_republish_datetime = (datetime.datetime.now()).strftime("%Y%m%d_%H%M%S.%f")

        time_difference = datetime.datetime.now() - dt

        # print(f"original_topic_sent_datetime = {original_topic_sent_datetime}")
        # print(f"topic_republish_datetime = {topic_republish_datetime}")
        print(f"time_difference = {time_difference}")

    def format_ros_topic(self, data, msg_type):

        if msg_type not in self.MSG_TYPE_MAP:
            print(f"msg_type {msg_type} not accommodated yet, skipping")
            return None

        if msg_type == "JointState":
            header = Header()
            header.stamp.sec = data['header']['stamp']['sec']
            header.stamp.nanosec = data['header']['stamp']['nanosec']
            header.frame_id = data['header']['frame_id']

            joint_state_msg = JointState()
            joint_state_msg.header = header
            joint_state_msg.name = data["name"]
            joint_state_msg.position = data["position"]
            joint_state_msg.velocity = data["velocity"]
            joint_state_msg.effort = data["effort"]
            return joint_state_msg

        if msg_type == "PoseStamped":
            header = Header()
            header.stamp.sec = data['header']['stamp']['sec']
            header.stamp.nanosec = data['header']['stamp']['nanosec']
            header.frame_id = data['header']['frame_id']

            pose_stamped_msg=PoseStamped()
            pose_stamped_msg.header=header
            pose=Pose(position=Point(**data["pose"]['position']),orientation=Quaternion(**data["pose"]['orientation']))
            pose_stamped_msg.pose=pose
            return pose_stamped_msg

        if msg_type == "TwistStamped":
            header = Header()
            header.stamp.sec = data['header']['stamp']['sec']
            header.stamp.nanosec = data['header']['stamp']['nanosec']
            header.frame_id = data['header']['frame_id']

            twist_stamped_msg=TwistStamped()
            twist_stamped_msg.header=header
            twist=Twist(linear=Vector3(**data["twist"]['linear']),angular=Vector3(**data["twist"]['angular']))
            twist_stamped_msg.twist=twist
            return twist_stamped_msg

    def main_execution(self):
        node_ready = False
        main_execution_start_time = time.time()
        while not self.main_execution_thread_stop_flag:

            if not node_ready:
                node_ready = True
                print("------- Main Thread Initiated! -------")

            time.sleep(1 / float(self.yaml_config["main_node_rate"]))

    def clean_exit(self):
        try:
            print("running_clean_exit...")
            self.main_execution_thread_stop_flag = True
            self.main_execution_thread.join()

        except Exception as e:
            print(e)


def main(args=None):
    rclpy.init(args=args)

    main_executor = MultiThreadedExecutor()
    topic_republisher = TopicRepublisher()
    main_executor.add_node(topic_republisher)

    shutdown_event = threading.Event()

    def signal_handler(sig, frame):
        print("exiting...")
        shutdown_event.set()
        rclpy.try_shutdown()
        topic_republisher.clean_exit()

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    def spin_executor(executor):
        try:
            while not shutdown_event.is_set():
                executor.spin_once()
        except Exception as e:
            print(f"Executor error: {e}\n{traceback.format_exc()}")
        finally:
            executor.shutdown()

    server_executor_thread = threading.Thread(target=spin_executor, args=(main_executor,))
    server_executor_thread.start()

    while rclpy.ok():
        time.sleep(1)


if __name__ == "__main__":
    main()
