#!/usr/bin/env python3
import glob
import json
import threading
import time

import os.path as osp

import rclpy.node
from rclpy.qos import QoSProfile, HistoryPolicy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup

from std_msgs.msg import String, Int32
from sensor_msgs.msg import JointState
from minder1_msgs.msg import MissionState

from minder1_main_control.task_action_client import TaskActionClient

from mpl_tools import common


class TaskStep:
    def __init__(self, step_id, time_from_previous, previous_step_id, task_work_path):
        self._step_id = step_id
        if "left" in self._step_id and "right" not in self._step_id:
            self._arm_id = "left"
        elif "right" in self._step_id and "left" not in self._step_id:
            self._arm_id = "right"
        elif "dual" in self._step_id and "left" not in self._step_id and "right" not in self._step_id:
            self._arm_id = "dual"
        else:
            raise ValueError(f"Step id {self._step_id} is illegal")

        assert time_from_previous >= 0, common.print_error("Time from previous must be non-negative")
        self._time_from_previous = time_from_previous
        self._previous_step_id = previous_step_id
        self._task_work_path = task_work_path

        self.states = ["not_started", "in_execution", "finished", "failed"]
        self._current_state = "not_started"

        self._is_selected = None

    def __repr__(self):
        return f"Task step '{self._step_id}' | state: {self._current_state}, is selected: {self._is_selected}"

    @classmethod
    def load_from_dict(cls, step_dict, task_work_path):
        step_id = step_dict.get("step_id")
        time_from_previous = step_dict.get("time_from_previous")
        previous_step_id = step_dict.get("previous_step_id")

        task_yaml_path = osp.join(task_work_path, f"{step_id}.yaml")
        if not osp.exists(task_yaml_path):
            raise FileNotFoundError(f"{task_yaml_path} does not exist")

        return cls(step_id, time_from_previous, previous_step_id, task_work_path)

    @property
    def full_path(self):
        task_file_full_path = osp.join(self._task_work_path, f"{self.step_id}.yaml")
        assert osp.exists(task_file_full_path)
        return task_file_full_path

    @property
    def state(self):
        return self._current_state

    @state.setter
    def state(self, state):
        if state not in self.states:
            raise ValueError(f"Invalid state: {state}")
        self._current_state = state

    @property
    def step_id(self):
        return self._step_id

    @property
    def arm_id(self):
        return self._arm_id

    @property
    def previous_step_id(self):
        return self._previous_step_id

    @property
    def time_from_previous(self):
        return self._time_from_previous

    @property
    def is_selected(self):
        return self._is_selected

    @is_selected.setter
    def is_selected(self, is_selected):
        assert isinstance(is_selected, bool)
        self._is_selected = is_selected

    def reset_selection(self):
        self._is_selected = None


class MultiMissionInterface:
    def __init__(self, logger):
        self._logger = logger

        self.configs = common.load_omega_config("shared")
        self.mission_work_path = osp.expanduser(
            osp.join(str(self.configs["workspace"]), self.configs["mission_dir_name"])
        )

        mission_config_path = osp.join(self.mission_work_path, "config.yaml")
        self.mission_configs = common.load_yaml(mission_config_path)

        if not osp.exists(self.mission_work_path):
            raise FileNotFoundError(f"Mission work path {self.mission_work_path} does not exist")

        self._current_mission = None
        self._selected_steps = None

        self._missions = {}
        self._load_mission_info()

    @property
    def current_mission(self):
        if isinstance(self._current_mission, str):
            return self._current_mission
        return ""

    def _load_mission_info(self):
        mission_file_paths = glob.glob(osp.join(self.mission_work_path, "mission_*.json"))
        if not mission_file_paths:
            raise ValueError(f"No 'mission_<mission_name>.json' was found in {self.mission_work_path}")

        for path in mission_file_paths:
            mission_name = osp.basename(path).replace("mission_", "").replace(".json", "")

            with open(path, "r") as f:
                steps_dict = json.load(f)

            task_steps = []
            unique_step_ids = []
            null_pid_n = 0
            for step_dict in steps_dict.get("steps"):
                task_step = TaskStep.load_from_dict(step_dict, self.mission_work_path)
                if task_step.step_id not in unique_step_ids:
                    unique_step_ids.append(task_step.step_id)
                else:
                    self._logger.error(f"⛔ Load '{mission_name}' raised error:")
                    raise ValueError(f"Step id must be unique, but found more than one '{task_step.step_id}'")

                if task_step.previous_step_id == "":
                    null_pid_n += 1

                task_steps.append(task_step)

            if null_pid_n != 1 and null_pid_n != 2:
                self._logger.error(f"⛔ Load '{mission_name}' raised error:")
                raise ValueError(f"There should be 1 or 2 previous step id be null, but {null_pid_n} were found")

            self._missions[mission_name] = task_steps

    def __repr__(self):
        mission_info = []
        for mission_name, steps in self._missions.items():
            mission_info.append(f"'{mission_name}': {len(steps)} steps")

        return "\n".join(mission_info)

    def select_mission(self, mission_name):
        """
        Selects a mission by name.

        Checks if the given mission name exists in the `_missions` dictionary.
        If the mission name is valid, it sets the `_current_mission` to this name.
        If there is already a current mission, it resets its step state before switching.
        Logs the selection of the new mission.

        Args:
            mission_name (str): The name of the mission to be selected.

        Returns:
            bool: `True` if the mission was successfully selected, `False` otherwise.
        """
        if mission_name not in self._missions.keys():
            self._logger.warning(f"Mission name '{mission_name}' is not known, known names are:")
            self._logger.info(self.__repr__())
            return False

        if self._current_mission is not None:
            self._reset_step_state()

        self._current_mission = mission_name
        self._logger.info(f"✅ Mission '{mission_name}' is selected")
        return True

    def get_all_mission_names(self):
        fixed_names = [k for k, v in sorted(self.mission_configs["mission_id"].items(), key=lambda item: item[1])]
        other_names = []
        for mission_name in self._missions:
            if mission_name not in fixed_names:
                other_names.append(mission_name)

        fixed_names.extend(sorted(other_names))
        return fixed_names

    def get_steps_status(self):
        """Determines the overall status of the selected steps.

        This method evaluates the states of all steps within `_selected_steps`
        and returns a single status that represents the collective state. If no
        steps are selected or `_selected_steps` is None, it is considered as not started.
        If any step has failed, the overall status is marked as failed. If all steps have
        finished successfully, the status is marked as finished. Otherwise, it checks if
        some steps have finished to mark it as partially finished, or else it is in execution.

        Returns:
            str: The status of the selected steps. Possible values are:
                - 'not_started': No steps have been selected or initialized.
                - 'failed': At least one step has failed.
                - 'finished': All selected steps have completed successfully.
                - 'partial_finished': Some, but not all, steps have finished.
                - 'in_execution': Steps are in the process of being executed, and none have finished yet.
        """
        if self._selected_steps is None:
            return "not_started"

        finished_count = 0
        for step in self._selected_steps:
            if step.state == "failed":
                return "failed"

            if step.state == "finished":
                finished_count += 1

        if finished_count == len(self._selected_steps):
            return "finished"

        if finished_count > 0:
            return "partial_finished"
        else:
            return "in_execution"

    def get_next_steps(self):
        if self._current_mission is None:
            raise ValueError("No mission selected, call 'select_mission' first")

        task_steps = self._missions[self._current_mission]

        selected_steps = []
        while not self._is_step_candidates_decided():
            for step in task_steps:
                if step.state == "finished":
                    continue

                if step.state == "in_execution":
                    continue

                if step.previous_step_id == "":
                    step.is_selected = True
                    if step not in selected_steps:
                        step.state = "in_execution"
                        selected_steps.append(step)
                    continue

                previous_step = self._get_current_mission_step_with_id(step.previous_step_id)
                if previous_step.is_selected is not None:
                    step.is_selected = False
                    continue

                if previous_step.state == "finished":
                    step.is_selected = True
                    if step not in selected_steps:
                        step.state = "in_execution"
                        selected_steps.append(step)

                if previous_step.state == "in_execution":
                    step.is_selected = False

        is_in_execution = self._is_any_step_in_execution()

        self._clear_selection_flag()
        if not selected_steps:
            if not is_in_execution:
                self._reset_step_state()
            return None, is_in_execution

        self._selected_steps = selected_steps
        return self._selected_steps, is_in_execution

    def _is_any_step_in_execution(self):
        for step in self._missions[self._current_mission]:
            if step.state == "in_execution":
                return True
        return False

    def _get_current_mission_step_with_id(self, step_id):
        task_steps = self._missions[self._current_mission]
        for step in task_steps:
            if step.step_id == step_id:
                return step

        raise ValueError(f"Step id {step_id} is not defined, check the mission JSON file")

    def _is_step_candidates_decided(self):
        task_steps = self._missions[self._current_mission]
        for step in task_steps:
            if step.state == "finished" or step.state == "in_execution":
                continue

            if step.previous_step_id == "":
                if len(task_steps) == 1:
                    return False
                continue

            previous_step = self._get_current_mission_step_with_id(step.previous_step_id)
            if step.is_selected is None and previous_step.state != "in_execution":
                return False

        return True

    def _clear_selection_flag(self):
        task_steps = self._missions[self._current_mission]
        for step in task_steps:
            step.reset_selection()

    def _reset_step_state(self):
        task_steps = self._missions[self._current_mission]
        for step in task_steps:
            step.state = "not_started"

        self._selected_steps = None
        self._logger.info(f"🔄 Mission '{self._current_mission}' refreshed for new execution")


class Timer:
    def __init__(self):
        self._start_time = None
        self._elapsed_time = 0
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._timer_thread = None

    def start(self):
        """Starts the timer."""
        with self._lock:
            if self._timer_thread is not None and self._timer_thread.is_alive():
                return  # Already running
            self._start_time = time.time() - self._elapsed_time
            self._stop_event.clear()
            self._timer_thread = threading.Thread(target=self._run)
            self._timer_thread.start()

    def _run(self):
        """Runs in a separate thread to keep track of elapsed time."""
        while not self._stop_event.is_set():
            current_time = time.time()
            with self._lock:
                self._elapsed_time = current_time - self._start_time
            time.sleep(0.1)  # Sleep for 100ms to reduce CPU usage

    def get_elapsed_time(self):
        """Returns the elapsed time in seconds."""
        with self._lock:
            if self._start_time is not None:
                if self._timer_thread is not None and self._timer_thread.is_alive():
                    return time.time() - self._start_time
                else:
                    return self._elapsed_time
            return 0

    def set_elapsed_time(self, seconds):
        """Sets the elapsed time in seconds."""
        should_start = self._timer_thread is not None
        self.reset()

        self._elapsed_time = seconds
        self._start_time = time.time() - self._elapsed_time
        if should_start:
            # Adjust start_time based on new elapsed_time
            self.start()

    def reset(self):
        """Resets the timer."""
        with self._lock:
            self._elapsed_time = 0
            self._start_time = None
            self._stop_event.set()
            if self._timer_thread is not None and self._timer_thread.is_alive():
                self._timer_thread.join()


class MissionContext:
    def __init__(self):
        self.time_params = {}
        self._count_params = {}
        self._bool_params = {}

    def _add_timer_param(self, param_name):
        """Adds a new timer parameter."""
        self.time_params[param_name] = Timer()

    def trigger_time_param(self, param_name):
        if param_name not in self.time_params:
            common.print_error(f"Time params do not contain {param_name}")
            return
        self.time_params[param_name].start()

    def get_time_param(self, param_name):
        assert param_name in self.time_params
        return self.time_params[param_name].get_elapsed_time()

    def set_time_param(self, param_name, sec):
        assert param_name in self.time_params
        self.time_params[param_name].set_elapsed_time(sec)

    def reset_time_param(self, param_name):
        assert param_name in self.time_params
        self.time_params[param_name].reset()

    def set_bool_param(self, param_name, value):
        assert param_name in self._bool_params
        self._bool_params[param_name] = value

    def get_bool_param(self, param_name):
        assert param_name in self._bool_params
        return self._bool_params[param_name]

    def set_count_param(self, param_name, n):
        assert param_name in self._count_params
        self._count_params[param_name] = n

    def increase_count_param(self, param_name, n=1):
        assert param_name in self._count_params
        self._count_params[param_name] += n

    def reset_count_param(self, param_name):
        assert param_name in self._count_params
        self._count_params[param_name] = 0

    def get_count_param(self, param_name):
        assert param_name in self._count_params
        return self._count_params[param_name]


class CongeeMissionContext(MissionContext):
    def __init__(self, logger):
        super().__init__()
        self._logger = logger
        self._current_mission = None

        self.time_param_keys = ["congee_cooked_time"]

        for k in self.time_param_keys:
            self._add_timer_param(k)

        self.count_param_keys = ["served_times"]

        for k in self.count_param_keys:
            self._count_params[k] = 0

        self.bool_param_keys = ["is_left_gripper_holding_object", "is_right_gripper_holding_object", "is_leaning"]
        for k in self.bool_param_keys:
            self._bool_params[k] = False

    @property
    def current_mission(self):
        if self._current_mission is None:
            return ""
        return self._current_mission

    @current_mission.setter
    def current_mission(self, mission):
        self._current_mission = mission

    @property
    def cook_status(self):
        if self.get_congee_cooked_time_in_seconds() == 0:
            return 0  # Not start

        if 0 < self.get_congee_cooked_time_in_seconds() < 3600:
            return 1  # Cooking

        return 2  # Cook finished

    def start_congee_cooked_timer(self):
        self.trigger_time_param("congee_cooked_time")
        self._logger.info("Congee cooked timer started")

    def reset_congee_cooked_timer(self):
        self.reset_time_param("congee_cooked_time")
        self._logger.info("Congee cooked timer reset")

    def get_congee_cooked_time_in_minutes(self):
        elapsed_sec = self.get_time_param("congee_cooked_time")
        return int(elapsed_sec // 60)

    def set_congee_cooked_time_in_minutes(self, minutes):
        self.set_time_param("congee_cooked_time", minutes * 60)

    def get_congee_cooked_time_in_seconds(self):
        elapsed_sec = self.get_time_param("congee_cooked_time")
        return elapsed_sec

    def set_congee_cooked_time_in_seconds(self, sec):
        self.set_time_param("congee_cooked_time", sec)

    def get_served_times(self):
        return self.get_count_param("served_times")

    def set_served_times(self, n):
        self.set_count_param("served_times", n)

    def get_left_gripper_holding_object(self):
        return self.get_bool_param("is_left_gripper_holding_object")

    def get_right_gripper_holding_object(self):
        return self.get_bool_param("is_right_gripper_holding_object")

    def set_left_gripper_holding_object(self, is_holding_object):
        self.set_bool_param("is_left_gripper_holding_object", is_holding_object)

    def set_right_gripper_holding_object(self, is_holding_object):
        self.set_bool_param("is_right_gripper_holding_object", is_holding_object)

    def try_update_timer(self, mission_name, is_mission_start):
        if mission_name == "cook_congee":
            if is_mission_start:
                self.reset_congee_cooked_timer()
            else:
                self.start_congee_cooked_timer()

    def try_update_count(self, mission_name):
        if mission_name in ["serve_congee", "add_congee", "lean_serve", "lean_add"]:
            self.increase_count_param("served_times")

        if mission_name == "cook_congee":
            self.reset_count_param("served_times")

    def try_alter_mission(self, mission_name):
        if mission_name in ["serve_congee", "add_congee", "lean_serve", "lean_add"]:
            if self.cook_status == 0:
                self._logger.warning(f"🟡 Mission '{mission_name}' altered to 'cook_not_start'")
                return "cook_not_start"
            elif self.cook_status == 1:
                self._logger.warning(f"🟡 Mission '{mission_name}' altered to 'in_cooking'")
                return "in_cooking"

            if self.get_served_times() < 12:
                if self.get_right_gripper_holding_object():
                    return "add_congee"
                return "serve_congee"

            if self.get_right_gripper_holding_object():
                return "lean_add"
            return "lean_serve"

        if mission_name in ["cook_congee", "add_water", "add_rice"]:
            if self.cook_status == 1:
                self._logger.warning(f"🟡 Mission '{mission_name}' altered to 'in_cooking'")
                return "in_cooking"

            if self.cook_status == 2:
                self._logger.warning(f"🟡 Mission '{mission_name}' altered to 'unable_to_cook'")
                return "unable_to_cook"

            return mission_name

        if mission_name in ["stop_serve"]:
            if self.cook_status < 2:
                return None

            if not self.get_right_gripper_holding_object() and not self.get_left_gripper_holding_object():
                self._logger.warning(f"🟡 Mission '{mission_name}' altered to 'reset' due to not holding object")
                return "reset"

            return "stop_serve"

        if mission_name in ["self_intro", "clean_table"]:
            if self.get_right_gripper_holding_object() or self.get_left_gripper_holding_object():
                return self.try_alter_mission("stop_serve")

        return mission_name

    def try_fetch_on_finish_action(self):
        if not self.current_mission:
            self._logger.error("Failed to fetch on finish action as current mission is none")
            return None

        if self.current_mission in ["cook_congee"]:
            return "cook_finished"

        if self.current_mission in ["serve_congee", "add_congee", "lean_serve", "lean_add"]:
            return "serve_finished"

        if self.current_mission in ["clean_table"]:
            return "clean_finished"

        return None


class MissionController(Node):
    def __init__(self):
        super().__init__("minder1_mission_controller")

        self._mmi = MultiMissionInterface(self.get_logger())

        self._mission_in_execution = False

        self._executor = MultiThreadedExecutor()
        self._left_arm_task_client = TaskActionClient("left")
        self._right_arm_task_client = TaskActionClient("right")
        self._dual_arm_task_client = TaskActionClient("dual")

        self._executor.add_node(self._left_arm_task_client)
        self._executor.add_node(self._right_arm_task_client)
        self._executor.add_node(self._dual_arm_task_client)

        self._executor_running = True
        self._executor_thread = threading.Thread(target=self._spin_executor)
        self._executor_thread.start()

        self._execution_cb_group = MutuallyExclusiveCallbackGroup()
        self._timer_ = self.create_timer(0.1, self._execution_callback, callback_group=self._execution_cb_group)

        self._mission_control_cb_group = MutuallyExclusiveCallbackGroup()
        self.mission_control_sub = self.create_subscription(
            String, "/mission_control", self._mission_control_cb, 10, callback_group=self._mission_control_cb_group
        )

        gripper_state_cb_group = MutuallyExclusiveCallbackGroup()
        gripper_state_cb_qos_profile = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5)
        self._left_state_sub = self.create_subscription(
            JointState,
            "/left_arm/franka_gripper_interface/joint_states",
            self._left_state_cb,
            qos_profile=gripper_state_cb_qos_profile,
            callback_group=gripper_state_cb_group,
        )
        self._right_state_sub = self.create_subscription(
            JointState,
            "/right_arm/franka_gripper_interface/joint_states",
            self._right_state_cb,
            qos_profile=gripper_state_cb_qos_profile,
            callback_group=gripper_state_cb_group,
        )

        self._mission_state_pub = self.create_publisher(MissionState, "/mission_state", 10)

        # Mission related context management
        self._mission_context = CongeeMissionContext(self.get_logger())
        self._cooked_time_pub = self.create_publisher(Int32, "/congee_cooked_time", 10)
        self._served_times_pub = self.create_publisher(Int32, "/served_times", 10)

    def _left_state_cb(self, msg):
        try:
            width = msg.position[0] * 2
            left_gripper_holding_object = bool((0.08 - width) > 8e-3)
            self._mission_context.set_left_gripper_holding_object(left_gripper_holding_object)
        except IndexError as e:
            self.get_logger().warning(f"Left gripper state callback raised {e}")

    def _right_state_cb(self, msg):
        try:
            width = msg.position[0] * 2
            right_gripper_holding_object = bool((0.08 - width) > 8e-3)
            self._mission_context.set_right_gripper_holding_object(right_gripper_holding_object)
        except IndexError as e:
            self.get_logger().warning(f"Right gripper state callback raised {e}")

    def _spin_executor(self):
        try:
            while self._executor_running:
                self._executor.spin_once(timeout_sec=0.01)
        except Exception as e:
            self.get_logger().error(f"Executor stopped with exception: {e}")

    def shutdown(self):
        self._executor_running = False
        self._executor.shutdown()
        self._executor_thread.join()
        self.destroy_node()

    def _mission_control_cb(self, msg):
        mission_name = msg.data
        self.set_mission_control_cmd(mission_name)

    def set_mission_control_cmd(self, mission_name):
        available_missions = self._mmi.get_all_mission_names()
        if mission_name not in available_missions:
            self.get_logger().warning(f"⛔ The mission name '{mission_name}' is not defined")
            self.get_logger().info(f"Available names are:\n{available_missions}")
            return None

        if self._mission_in_execution:
            self.get_logger().warning(
                f"Mission {self._mmi.current_mission} is in execution, {mission_name} will not be executed"
            )
            return None

        final_mission_name = self._mission_context.try_alter_mission(mission_name)
        self._mission_context.current_mission = final_mission_name

        if final_mission_name != mission_name:
            self.get_logger().info(f"🔁 Mission name altered from {mission_name} to {final_mission_name}")

        if not self._mmi.select_mission(final_mission_name):
            return None

        # Mission related context management
        self._mission_context.try_update_timer(self._mmi.current_mission, is_mission_start=True)
        self._mission_context.try_update_count(self._mmi.current_mission)

        # Update mission state to be in execution
        msg = MissionState()
        msg.mission = final_mission_name
        msg.state = MissionState.IN_EXECUTION
        self._mission_state_pub.publish(msg)

        self._mission_in_execution = True
        self._get_steps_and_execute()

        return final_mission_name

    def set_mission_context(self, context):
        if context == "serve":
            self._mission_context.set_congee_cooked_time_in_minutes(60)
            self.get_logger().info("⌛ Got serve ready context, set cook time to be 60 min")
        elif context == "prepare":
            self._mission_context.reset_congee_cooked_timer()
            self._mission_context.reset_count_param("served_times")
            self.get_logger().info("🕛 Got serve not ready context, cook timer and served times reset")

    def _execution_callback(self):
        state_str = self._mmi.get_steps_status()

        if state_str == "finished":
            self._get_steps_and_execute()
        elif state_str == "partial_finished":
            self._get_steps_and_execute()
        elif state_str == "failed" or state_str == "not_started":
            self._mission_in_execution = False

            msg = MissionState()
            msg.mission = self._mmi.current_mission
            msg.state = MissionState.FAILED
            self._mission_state_pub.publish(msg)

        # Mission related context management
        self._publish_context()

    def _publish_context(self):
        cooked_time_sec = self._mission_context.get_congee_cooked_time_in_seconds()
        cooked_time_min = self._mission_context.get_congee_cooked_time_in_minutes()
        msg = Int32()

        if cooked_time_sec > 0 and cooked_time_min == 0:
            cooked_time_min = 1
        msg.data = cooked_time_min
        self._cooked_time_pub.publish(msg)

        served_times = self._mission_context.get_served_times()
        msg = Int32()
        msg.data = served_times
        self._served_times_pub.publish(msg)

    def _get_steps_and_execute(self):
        task_steps, is_in_execution = self._mmi.get_next_steps()

        if task_steps is None:
            if is_in_execution:
                return

            self._mission_in_execution = False

            msg = MissionState()
            msg.mission = self._mmi.current_mission
            msg.state = MissionState.FINISHED
            self._mission_state_pub.publish(msg)

            self.get_logger().info(f"============ Mission '{self._mmi.current_mission}' finished ============")

            # Mission related context management
            self._mission_context.try_update_timer(self._mmi.current_mission, is_mission_start=False)
            return

        for step in task_steps:
            if "left" in step.step_id:
                self.get_logger().info(f"=============== {step.step_id} ===============")
                self._left_arm_task_client.send_goal(step)
            elif "right" in step.step_id:
                self.get_logger().info(f"=============== {step.step_id} ===============")
                self._right_arm_task_client.send_goal(step)
            elif "dual" in step.step_id:
                self.get_logger().info(f"=============== {step.step_id} ===============")
                self._dual_arm_task_client.send_goal(step)
            else:
                raise NotImplementedError


def main():
    mmi = MultiMissionInterface(rclpy.node.get_logger("mmi"))
    mmi.select_mission("add_rice")
    mmi.select_mission("cook_congee")

    common.print_info(mmi.get_all_mission_names())

    count = 0
    while True:
        selected_steps, is_in_execution = mmi.get_next_steps()

        if selected_steps is None:
            common.print_info(is_in_execution)
            break

        for step in selected_steps:
            step.state = "finished"
        # if count != 3:
        #     for step in selected_steps:
        #         step.state = "finished"
        # else:
        #     selected_steps[0].state = "in_execution"
        #     selected_steps[1].state = "finished"

        count += 1
        common.print_info(f"Step {count}: --- mission in execution {is_in_execution}")
        for s in selected_steps:
            common.print_info(s)


if __name__ == "__main__":
    main()
