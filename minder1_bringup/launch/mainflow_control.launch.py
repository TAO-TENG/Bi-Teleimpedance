# Copyright (c) 2024-2025. SOTA Robotics (HK) Limited.

from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    venv_str = str(os.path.expanduser("~/openmind/.venv/lib/python3.10/site-packages"))
    os.environ["PYTHONPATH"] = f"{venv_str}:" + os.environ.get("PYTHONPATH", "")

    return LaunchDescription(
        [
            Node(
                package="minder1_main_control",
                executable="minder1_mission_center",
                output="screen",
            ),
            Node(
                package="minder1_main_control",
                executable="minder1_llm_interaction",
                output="screen",
            ),
        ]
    )
