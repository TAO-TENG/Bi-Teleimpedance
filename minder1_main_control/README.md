# minder1_main_control

## Dependencies

```shell
sudo apt-get install libsdl2-ttf-dev libsdl2-mixer-dev portaudio19-dev ffmpeg
```

```shell
pip install PyAudio pydub chattts accelerate>=0.26.0
```

### Install Ollama

```shell
curl -fsSL https://ollama.com/install.sh | sh
```

## Launch file

Use the following launch file to start all nodes in main control:

```shell
ros2 launch minder1_bringup mainflow_control.launch.py
```

## Mission Control Node

1. Launch the node [minder1_mission_control.py](./scripts/minder1_mission_control.py):

   ```shell
   
   ```
   
2. Send to the topic to run mission:

   ```shell
   ros2 topic pub -1 /mission_control std_msgs/String "{'data': 'add_water'}"
   ```

## Task Server Node

1. Launch the task server: [minder1_task_server.py](./scripts/minder1_task_server.py)

2. Start the execution in either `rosbag_only`, `model_first`, `waypoints`, or `reset` modes by giving the
   full task file path in the commands:

   ```shell
   ros2 action send_goal /left_arm_task_actuation minder1_actuation_interface/action/ArmActuation "{'task_file': '~/openmind_ws/mission/mission_test/task_1.yaml'}"
   ```

3. You can use the following commands to `stop`, `pause`, or `resume` the execution regardless which arm used:

   ```shell
   ros2 topic pub -1 /task_control std_msgs/String "{'data': 'stop'}"
   ```
