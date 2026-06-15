# minder1_bringup
   
## FT sensor Calibration

### Hardware preparation

Turn on the power switch of the FT sensors, you should see the green light of the sensor on.

### Launch and Scripts Process
1. Configure the launch file `dual(left/right)_arm_FT_calibration.launch.py` 
    with correct `name_pace == left/right_(leader_)arm`
2. Configure the launch file `dual(left/right)_arm_FT_calibration.launch.py` 
    with correct topic of `high(low)_freq_topics`.
2. Start main program for (left/right/dual) robot control with `use_wrench_sensor` set to `false` and 
correct `robot_ip` and `wrench_sensor_ip`:
   ```shell
   ros2 launch minder1_bringup dual_arm_FT_calibration.launch.py robot_ip:=192.168.0.104 wrench_sensor_ip:=192.168.0.112 use_wrench_sensor:=false
   ```
3. Start the identification script with <arm_id> (left_arm/right_arm/bimanual_arms) and <wrench_sensor_ip> <wrench_sensor_ip_1>:
   ```shell
   ros2 run minder1_franka_interface minder1_ft_sensor_identification.launch.py right_arm 192.168.0.112
   ```
   **Both arms will move after running the script**
   **All calibration results are saved in ros2_ws/install/minder1_bringup/share/minder1_bringup/config/**
4. Change the text `0` to `0.0` in  `left_(leader/follower_)gripper_params.yaml` or `right_(leader/follower_)gripper_param.yaml` to prevent the program from reading errors.
5. Start main program for (left/right) robot control with `use_wrench_sensor` set to `true`:
   ```shell
   ros2 launch minder1_bringup right_arm_FT_calibration robot_ip:=192.168.0.104 wrench_sensor_ip:=192.168.0.112 use_wrench_sensor:=true
   ```
6. Check the calibration results by starting script and plot corresponding sensor_wrench topic
   ```shell
   ros2 run minder1_franka_debug_check_gravity_compensation
   ```
   
## Leader-follower based teleoperation

1. Set the parameter named `use_wrench_sensor` in `robot node` and `minder1_msg_helper_node` in `leader_follower_left(right/dual)_arm.launch.py`

1. Start main program for robot controlling:
   ```shell
   ros2 launch minder1_bringup leader_follower_left_arm.launch.py
   ```
   or
   ```shell
   ros2 launch minder1_bringup leader_follower_right_arm.launch.py
   ```
   or
      ```shell
   ros2 launch minder1_bringup leader_follower_dual_arm.launch.py
   ```
   > [!CAUTION] 
   > 
   > Please remember to confirm the name of the external wrench published from
   >the follower arm for leader arm simulation. If using F/T sensor, the topic names should
   >look like this
   >
   >"source_wrench_topics": [ "/left_arm/control_interface/external_ee_wrench_to_link0"]
   >   
   >else should be look like this:
   > 
   >"source_wrench_topics": [ "/left_arm/control_interface/sensor_ee_wrench_to_link0"]

2. Start cameras:
   ```shell
   ros2 launch minder1_bringup multi_camera_interface.launch.py
   ```
3. Configure the names of topics needed to be recorded in `minder1_bringup gripper_helper.launch.py`.
4. Start gripper helper:
   ```shell
   ros2 launch minder1_bringup gripper_helper.launch.py
   ```
4. Start recording ros bag:
   Starting gripper helper in step 3 will bringup a window like this:

   <img alt="sdl_window" src="./doc/sdl_window.png" width="600"/>
   
   With the window focused:
   Press `s` button will start recording the topics defined in the launch file with ros2 bag.
   Press `s` again will stop recording. The recorded bag file can be replayed like this:
   ```text
   ros2 bag play --loop xxx.db3
   ```
## Diffusion Policy Rollout (Joint Position Control)
1. Start the camera topics by launching
   ```shell
   ros2 launch minder1_bringup multi_camera_interface.launch.py
   ```
   Remember to change the camera topics in the list to be published.
2. Start the joint position control by launching
   ```shell
   ros2 launch minder1_bringup right_arm_joint_position_control.launch.py
   ```
3. Start the main control program
   ```shell
   ros2 run minder1_policy_learning 6_inference_dp.py -i [model_name] -e [epoch]
   ```
   Finally, the robot interface will control the robot to move according to the
yaml file the same as the one taken by model_interface.

## Diffusion Policy Rollout (Cartesian Impedance Control)
1. Start the camera topics by launching
   ```shell
   ros2 launch minder1_bringup multi_camera_interface.launch.py
   ```
   Remember to change the camera topics in the list to be published.
2. Configure the `use_wrench_sensor` `use_energy_tank` and other parameters in
`right(left/dual)_arm_cartesian.launch.py`
3. Start the joint position control by launching
   ```shell
   ros2 launch minder1_bringup right(left/dual)_arm_cartesian.launch.py
   ```
3. Start the main control program
   ```shell
   ros2 run minder1_policy_learning 6_inference_dp.py -i [model_name] -e [epoch]
   ```
   Finally, the robot interface will control the robot to move according to the
yaml file the same as the one taken by model_interface.