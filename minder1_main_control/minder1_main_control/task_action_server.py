import os.path as osp
import time

import numpy as np
import sdl2
import sdl2.ext
import sdl2.sdlttf
import sdl2.sdlmixer

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.action import ActionServer
from rclpy.node import Node

from std_msgs.msg import String
from minder1_msgs.msg import MissionState
from minder1_msgs.srv import SetIntuitiveJointDiscountFactors, SetIntuitiveJointStiffness
from minder1_actuation_interface.action import ArmActuation

from minder1_main_control.robot_interface import ExecutionResult, ComposedRobotInterface
from minder1_main_control.rosbag_interface import MultiBagInterface
from minder1_main_control.model_interface import MultiModelInterface
from minder1_main_control.mission_interface import MultiMissionInterface

from mpl_tools import common

__all__ = ["TaskControlPanel", "TaskServer"]


class TaskControlPanel(Node):
    def __init__(self, task_callbacks, mission_context_callbacks, mission_control_callbacks):
        super().__init__("task_control_panel")
        self._mmi = MultiMissionInterface(self.get_logger())

        if callable(task_callbacks):
            self.task_callbacks = [task_callbacks]
        else:
            self.task_callbacks = list(task_callbacks)

        if callable(mission_context_callbacks):
            self.mission_context_callbacks = [mission_context_callbacks]
        else:
            self.mission_context_callbacks = list(mission_context_callbacks)

        if callable(mission_control_callbacks):
            self.mission_control_callbacks = [mission_control_callbacks]
        else:
            self.mission_control_callbacks = list(mission_control_callbacks)

        self.window = None
        self._running = True

        sdl2.ext.init()
        sdl2.sdlttf.TTF_Init()
        sdl2.SDL_Init(sdl2.SDL_INIT_AUDIO)
        sdl2.sdlmixer.Mix_OpenAudio(44100, sdl2.sdlmixer.AUDIO_S16SYS, 2, 1024)

        self.window = sdl2.ext.Window("TaskControlPanel", size=(950, 750))
        self.window.show()

        self._is_stopped = False
        self._is_paused = False
        self._is_on_skip = False
        self._is_ready_to_serve = False

        self._bg_color = sdl2.ext.Color(24, 22, 27)
        self._inactive_color = sdl2.ext.Color(227, 227, 227)
        self._active_color = sdl2.ext.Color(106, 243, 189)

        self._stop_color = sdl2.ext.Color(227, 73, 75)
        self._pause_color = sdl2.ext.Color(244, 222, 103)
        self._skip_color = sdl2.ext.Color(27, 117, 254)

        self._black_font_color = sdl2.SDL_Color(10, 10, 10)
        self._gray_font_color = sdl2.SDL_Color(100, 100, 100)

        self._f_keys = {
            sdl2.SDLK_1: "1",
            sdl2.SDLK_2: "2",
            sdl2.SDLK_3: "3",
            sdl2.SDLK_4: "4",
            sdl2.SDLK_5: "5",
            sdl2.SDLK_6: "6",
            sdl2.SDLK_7: "7",
            sdl2.SDLK_8: "8",
            sdl2.SDLK_9: "9",
            sdl2.SDLK_0: "0",
            sdl2.SDLK_MINUS: "-",
            sdl2.SDLK_EQUALS: "=",
            sdl2.SDLK_LEFTBRACKET: "[",
            sdl2.SDLK_RIGHTBRACKET: "]",
            sdl2.SDLK_SEMICOLON: ";",
            sdl2.SDLK_QUOTE: "'",
        }

        self._mb_w = 175
        self._mb_h = 80
        self._mb_s = 50
        self._mb_c = 4

        self._mission_buttons = {}
        for i, name in enumerate(self._mmi.get_all_mission_names()):
            self._mission_buttons[name] = (
                self._mb_s * (i % self._mb_c + 1) + self._mb_w * (i % self._mb_c),
                self._mb_s * (i // self._mb_c + 1) + (self._mb_h * (i // self._mb_c)),
            )
            common.print_warning(f"Adding {name}: {self._mission_buttons[name]}")

        self._cb_w = 100
        self._cb_h = 100
        self._cb_s = 50

        self._control_buttons = {"stop": (200, 600), "pause": (350, 600), "skip": (500, 600), "serve": (650, 600)}

        resource = sdl2.ext.Resources(__file__, "../resource")
        font_path = str(resource.get_path("Teko-Regular.ttf")).encode("utf-8")
        if not osp.exists(font_path):
            raise FileNotFoundError(f"Font path {font_path} does not exist")

        self._start_mp3_path = str(resource.get_path("mission_start.mp3"))
        if not osp.exists(self._start_mp3_path):
            raise FileNotFoundError(f"MP3 path {self._start_mp3_path} does not exist")

        self._stop_mp3_path = str(resource.get_path("mission_stop.mp3"))
        if not osp.exists(self._stop_mp3_path):
            raise FileNotFoundError(f"MP3 path {self._stop_mp3_path} does not exist")

        self._regular_font = sdl2.sdlttf.TTF_OpenFont(font_path, 24)
        self._small_font = sdl2.sdlttf.TTF_OpenFont(font_path, 18)

        self.factory = sdl2.ext.Renderer(self.window, flags=sdl2.SDL_RENDERER_PRESENTVSYNC)

        self._mission_sub = self.create_subscription(MissionState, "/mission_state", self._mission_state_cb, 10)

        # Subscribe to follow voice command
        self._mission_control_sub = self.create_subscription(
            String, "/llm/mission_control", self._mission_control_cb, 10
        )

        self._current_mission = None

    @property
    def is_paused(self):
        return self._is_paused

    @is_paused.setter
    def is_paused(self, is_paused):
        self._is_paused = is_paused

    def _mission_state_cb(self, msg):
        if self._current_mission is not None and msg.state != MissionState.IN_EXECUTION:
            self._current_mission = None

    def _mission_control_cb(self, msg):
        if msg.data == self._current_mission:
            return

        self._mission_logic(msg.data)

    def run(self):
        while self._running:
            self.handle_events()
            self.render()
            time.sleep(0.01)

    def handle_events(self):
        for event in sdl2.ext.get_events():
            if event.type == sdl2.SDL_MOUSEBUTTONDOWN:
                x, y = event.button.x, event.button.y
                self.check_button_click(x, y)
            elif event.type == sdl2.SDL_MOUSEBUTTONUP:
                x, y = event.button.x, event.button.y
                self.reset_buttons(x, y)
            elif event.type == sdl2.SDL_KEYDOWN:
                if event.key.keysym.sym == sdl2.SDLK_SPACE:
                    self._pause_logic()
                elif event.key.keysym.sym == sdl2.SDLK_ESCAPE:
                    self._stop_logic()
                elif event.key.keysym.sym == sdl2.SDLK_TAB:
                    self._skip_logic()
                elif event.key.keysym.sym == sdl2.SDLK_RETURN:
                    self._serve_logic()
                elif event.key.keysym.sym in self._f_keys.keys():
                    idx = list(self._f_keys.keys()).index(event.key.keysym.sym)
                    try:
                        self._mission_logic(list(self._mission_buttons.keys())[idx])
                    except IndexError:
                        self.get_logger().error(f"No mission {idx} available")
            elif event.type == sdl2.SDL_KEYUP:
                if event.key.keysym.sym == sdl2.SDLK_TAB:
                    self._is_on_skip = False
                    self.render()

    def check_button_click(self, x, y):
        for button, (bx, by) in self._control_buttons.items():
            if bx <= x <= bx + self._cb_w and by <= y <= by + self._cb_h:
                if button == "stop":
                    self._stop_logic()
                    return

                if button == "pause":
                    self._pause_logic()
                    return

                if button == "skip":
                    self._skip_logic()
                    return

                if button == "serve":
                    self._serve_logic()

        for button, (bx, by) in self._mission_buttons.items():
            if bx <= x <= bx + self._mb_w and by <= y <= by + self._mb_h:
                self._mission_logic(button)
                return

    def _stop_logic(self):
        self._is_stopped = not self._is_stopped
        if self._is_stopped:
            for callback in self.task_callbacks:
                callback("stop")
            self._current_mission = None
        else:
            for callback in self.task_callbacks:
                callback("release")

        self.render()

    def _pause_logic(self):
        self._is_paused = not self._is_paused
        if self._is_paused:
            for callback in self.task_callbacks:
                callback("pause")
        else:
            for callback in self.task_callbacks:
                callback("resume")

        self.render()

    def _skip_logic(self):
        self._is_on_skip = True
        for callback in self.task_callbacks:
            callback("skip")

        self.render()

    def _serve_logic(self):
        self._is_ready_to_serve = not self._is_ready_to_serve
        self.render()

        if self._is_ready_to_serve:
            for callback in self.mission_context_callbacks:
                callback("serve")
            self._play_mp3(self._start_mp3_path)
        else:
            for callback in self.mission_context_callbacks:
                callback("prepare")
            self._play_mp3(self._stop_mp3_path)

    def _mission_logic(self, name):
        if self._current_mission is not None:
            self.get_logger().warning(f"🟡 '{self._current_mission}' in execution, '{name}' cannot be set")
            return

        final_mission_name = None
        for callback in self.mission_control_callbacks:
            final_mission_name = callback(name)

        if final_mission_name is None:
            self.get_logger().error(f"⛔ Failed to select mission {name}")
            return

        self._current_mission = final_mission_name
        self.get_logger().info(f"🟣 Mission '{self._current_mission}' selected by task panel")
        self._play_mp3(self._start_mp3_path)

    def reset_buttons(self, x, y):
        for button, (bx, by) in self._control_buttons.items():
            if bx <= x <= bx + self._cb_w and by <= y <= by + self._cb_h:
                if button == "skip":
                    self._is_on_skip = False

        self.render()

    def render(self):
        self.factory.color = self._bg_color
        self.factory.clear()
        for button in self._control_buttons:
            if button == "stop":
                button_str = "STOP\n(ESC)"
                if self._is_stopped:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._stop_color,
                    )
                else:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._inactive_color,
                    )
            elif button == "pause":
                button_str = "PAUSE\n(SPACE)"
                if self._is_paused:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._pause_color,
                    )
                else:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._inactive_color,
                    )
            elif button == "skip":
                button_str = "SKIP\n(TAB)"
                if self._is_on_skip:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._skip_color,
                    )
                else:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._inactive_color,
                    )
            elif button == "serve":
                button_str = "SERVE\n(ENTER)"
                if self._is_ready_to_serve:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._active_color,
                    )
                else:
                    self.factory.fill(
                        (
                            self._control_buttons[button][0],
                            self._control_buttons[button][1],
                            self._cb_w,
                            self._cb_h,
                        ),
                        self._inactive_color,
                    )
            else:
                raise NotImplementedError

            textures, max_width, total_height = self.render_multiline_text(button_str)

            button_rect = sdl2.SDL_Rect(
                self._control_buttons[button][0], self._control_buttons[button][1], max_width, total_height
            )

            y_offset = button_rect.y
            for texture, width, height in textures:
                dst_rect = sdl2.SDL_Rect(
                    button_rect.x + (self._cb_w - width) // 2, y_offset + (self._cb_h - height) // 2, width, height
                )
                sdl2.SDL_RenderCopy(self.factory.renderer, texture, None, dst_rect)
                y_offset += height - 8

            for texture, _, _ in textures:
                sdl2.SDL_DestroyTexture(texture)

        for i, button in enumerate(self._mission_buttons):
            key_str = list(self._f_keys.values())[i]
            button_str = f"{button.upper()}\n({key_str})"
            if button == self._current_mission:
                self.factory.fill(
                    (
                        self._mission_buttons[button][0],
                        self._mission_buttons[button][1],
                        self._mb_w,
                        self._mb_h,
                    ),
                    self._active_color,
                )
            else:
                self.factory.fill(
                    (
                        self._mission_buttons[button][0],
                        self._mission_buttons[button][1],
                        self._mb_w,
                        self._mb_h,
                    ),
                    self._inactive_color,
                )

            textures, max_width, total_height = self.render_multiline_text(button_str)

            button_rect = sdl2.SDL_Rect(
                self._mission_buttons[button][0], self._mission_buttons[button][1], max_width, total_height
            )

            y_offset = button_rect.y
            for texture, width, height in textures:
                dst_rect = sdl2.SDL_Rect(
                    button_rect.x + (self._mb_w - width) // 2, y_offset + (self._mb_h - height) // 2, width, height
                )
                sdl2.SDL_RenderCopy(self.factory.renderer, texture, None, dst_rect)
                y_offset += height - 8

            for texture, _, _ in textures:
                sdl2.SDL_DestroyTexture(texture)

        self.factory.present()

    def render_multiline_text(self, text):
        lines = text.split("\n")

        textures = []
        total_height = 0
        max_width = 0

        for i, line in enumerate(lines):
            if i == 0:
                text_surface = sdl2.sdlttf.TTF_RenderText_Blended(
                    self._regular_font, line.encode("utf-8"), self._black_font_color
                )
            else:
                text_surface = sdl2.sdlttf.TTF_RenderText_Blended(
                    self._small_font, line.encode("utf-8"), self._gray_font_color
                )

            if not text_surface:
                raise RuntimeError(f"Failed to render text: {sdl2.sdlttf.TTF_GetError()}")

            texture = sdl2.SDL_CreateTextureFromSurface(self.factory.renderer, text_surface)
            if not texture:
                sdl2.SDL_FreeSurface(text_surface)
                raise RuntimeError(f"Failed to create texture: {sdl2.SDL_GetError()}")

            width = text_surface.contents.w
            height = text_surface.contents.h

            max_width = max(max_width, width)
            total_height += height

            textures.append((texture, width, height))
            sdl2.SDL_FreeSurface(text_surface)

        return textures, max_width, total_height

    @staticmethod
    def _play_mp3(mp3_file_path):
        chunk = sdl2.sdlmixer.Mix_LoadMUS(mp3_file_path.encode())
        if chunk is None:
            print("Failed to load music file:", sdl2.sdlmixer.Mix_GetError())
            return

        sdl2.sdlmixer.Mix_PlayMusic(chunk, 1)

        while sdl2.sdlmixer.Mix_PlayingMusic() != 0:
            sdl2.SDL_Delay(100)

        sdl2.sdlmixer.Mix_FreeMusic(chunk)

    def shutdown(self):
        """Shuts down the TaskControlPanel and releases all resources."""
        self._running = False

        # Unsubscribe from topics
        self.destroy_subscription(self._mission_sub)
        self.destroy_subscription(self._mission_control_sub)

        # Close fonts
        if self._regular_font:
            sdl2.sdlttf.TTF_CloseFont(self._regular_font)
            self._regular_font = None
        if self._small_font:
            sdl2.sdlttf.TTF_CloseFont(self._small_font)
            self._small_font = None
        if self.window:
            self.window.close()
            self.window = None

        sdl2.sdlmixer.Mix_CloseAudio()
        sdl2.sdlttf.TTF_Quit()
        sdl2.SDL_Quit()

        # Call the parent class's shutdown method
        super().destroy_node()


class TaskServer(Node):
    def __init__(self):
        super().__init__("minder1_task_server")
        self.robot_interface = ComposedRobotInterface(self.get_logger())

        self._is_paused = False
        self._is_stopped = False
        self._is_skipped = False

        self._is_in_delay = False

        self._is_in_execution = {"left": False, "right": False, "dual": False}

        self._task_commands = ["stop", "release", "pause", "resume", "skip"]
        self._cmd_cb_group = MutuallyExclusiveCallbackGroup()
        self._task_control_sub = self.create_subscription(
            String,
            "task_control",
            self._task_control_cb,
            10,
            callback_group=self._cmd_cb_group,
        )

        self.rosbag_interface_left = MultiBagInterface("left", self.get_logger())
        self.model_interface_left = MultiModelInterface("left", self.get_logger())

        self.rosbag_interface_right = MultiBagInterface("right", self.get_logger())
        self.model_interface_right = MultiModelInterface("right", self.get_logger())

        self.rosbag_interface_dual = MultiBagInterface("dual", self.get_logger())
        self.model_interface_dual = MultiModelInterface("dual", self.get_logger())

        self._left_arm_set_stiffness_client = self.create_client(
            SetIntuitiveJointStiffness, "/left_arm/control_interface/set_intuitive_joint_stiffness"
        )

        self._right_arm_set_stiffness_client = self.create_client(
            SetIntuitiveJointStiffness, "/right_arm/control_interface/set_intuitive_joint_stiffness"
        )

        self._left_arm_set_discount_client = self.create_client(
            SetIntuitiveJointDiscountFactors, "/left_arm/control_interface/set_intuitive_joint_discount_factors"
        )

        self._right_arm_set_discount_client = self.create_client(
            SetIntuitiveJointDiscountFactors, "/right_arm/control_interface/set_intuitive_joint_discount_factors"
        )

        self._move_modes = ["model_first", "rosbag_only", "reset", "waypoints"]
        self._left_act_cb_group = MutuallyExclusiveCallbackGroup()
        self._left_action_server = ActionServer(
            self,
            ArmActuation,
            "left_arm_task_actuation",
            self._left_execute_callback,
            callback_group=self._left_act_cb_group,
        )
        self._right_act_cb_group = MutuallyExclusiveCallbackGroup()
        self._right_action_server = ActionServer(
            self,
            ArmActuation,
            "right_arm_task_actuation",
            self._right_execute_callback,
            callback_group=self._right_act_cb_group,
        )
        self._dual_act_cb_group = MutuallyExclusiveCallbackGroup()
        self._dual_action_server = ActionServer(
            self,
            ArmActuation,
            "dual_arm_task_actuation",
            self._dual_execute_callback,
            callback_group=self._dual_act_cb_group,
        )

        self.get_logger().info("🟢 Task server ready")

    def shutdown(self):
        self.robot_interface.shutdown()
        self.destroy_node()

    def get_task_paused(self):
        return self.robot_interface.is_paused

    def set_task_control_cmd(self, task_command):
        """
        Sets the task control command for the robot interface.

        Args:
            task_command (str): The command to be executed. Must be one of the allowed commands:
                                'stop', 'release', 'pause', 'resume', 'skip'.

        Returns:
            bool: Is the task server paused.

        Raises:
            AssertionError: If `task_command` is not in the list of allowed commands.
        """
        common.assert_value_in_list(task_command, self._task_commands)
        if task_command == "stop":
            self.robot_interface.force_stop()
            self._is_stopped = True
        elif task_command == "release":
            self.robot_interface.release_stop()
            self._is_stopped = False
        elif task_command == "pause":
            self.robot_interface.pause()
            self._is_paused = True
        elif task_command == "resume":
            self.robot_interface.resume()
            self._is_paused = False
        elif task_command == "skip":
            for k, v in self._is_in_execution.items():
                if v:
                    self._is_skipped = True
                    if not self._is_in_delay:
                        self.robot_interface.skip()
                    break
        else:
            self.get_logger().warning(f"Unrecognized cmd for task action server: {task_command}")
            self.get_logger().warning(f"Allowed commands are: {self._task_commands}")

        return self.get_task_paused()

    def _task_control_cb(self, msg):
        self.set_task_control_cmd(msg.data)

    def _goal_execution(self, goal_handle, arm_id):
        """
        Executes the goal for a specified robotic arm based on the provided task file and delay.

        Args:
            goal_handle (rclpy.action.server.ServerGoalHandle): The goal handle containing the request details.
            arm_id (str): The identifier for the robotic arm to execute the task.

        Returns:
            ArmActuation.Result: An object containing the result of the execution.

        Raises:
            None
        """
        result = ArmActuation.Result()

        if self._is_stopped:
            result.arm_result = ["terminated"]
            return result

        task_file = osp.expanduser(goal_handle.request.task_file)
        if not osp.exists(task_file):
            self.get_logger().error(f"Goal aborted as task file '{task_file}' does not exist.")
            goal_handle.abort()
            result.arm_result = ["failed"]
            return result

        task_config = common.load_yaml(task_file)
        if "arm_id" not in task_config or task_config["arm_id"] != arm_id:
            self.get_logger().error(f"The 'arm_id' key must be defined and be the same as {arm_id}")
            goal_handle.abort()
            result.arm_result = ["failed"]
            return result

        task_name = osp.basename(task_file).replace(".yaml", "")
        self.get_logger().info(f"⏩ Executing '{arm_id}' arm task '{task_name}'")

        self._is_in_execution[arm_id] = True

        feedback_msg = ArmActuation.Feedback()
        feedback_msg.arm_acknowledge_result = ["in progress"]
        goal_handle.publish_feedback(feedback_msg)

        if task_config["is_testing"]:
            begin_time = time.time()
            while rclpy.ok():
                elapsed_time = time.time() - begin_time
                if elapsed_time > 3:
                    break

                self.get_logger().warning(f"Testing '{task_name}', fake execution {elapsed_time:.2f}/3 sec")
                time.sleep(0.5)
        else:
            execution_result = self._set_robot_interface_and_execute(arm_id, task_config)
            if execution_result.result == "failed":
                goal_handle.abort()
                self.get_logger().error(f"🚫 Task '{task_name}' failed")
                result.arm_result = ["failed"]
                self._is_in_execution[arm_id] = False
                return result

            if execution_result.result == "terminated":
                goal_handle.abort()
                self.get_logger().warning(f"⚠ Task '{task_name}' terminated")
                result.arm_result = ["terminated"]
                self._is_in_execution[arm_id] = False
                return result

        goal_handle.succeed()
        result.arm_result = ["succeed"]
        self.get_logger().info(f"🏁 Task '{task_name}' succeed")
        self._is_in_execution[arm_id] = False
        return result

    def _handle_delay(self, goal_handle, arm_id):
        delay = goal_handle.request.delay
        if delay > 0:
            self._is_in_delay = True
            self._is_in_execution[arm_id] = True
            begin_time = time.time()
            elapsed_time = 0

            while rclpy.ok():
                if self._is_stopped:
                    goal_handle.abort()
                    result = ArmActuation.Result()
                    result.arm_result = ["terminated"]
                    self._is_in_delay = False
                    self._is_in_execution[arm_id] = False
                    return result

                if self._is_skipped:
                    self._is_skipped = False
                    self._logger.warning("🔵 Delay skipped as as 'skip' is triggered")
                    break

                current_time = time.time()
                if not self._is_paused:
                    elapsed_time += current_time - begin_time

                begin_time = current_time

                if elapsed_time >= delay:
                    break

                self._logger.info(f"Delaying for {elapsed_time:.2f}/{delay:.2f} seconds")
                time.sleep(max(0.0, min(0.5, delay - elapsed_time)))

        self._is_in_delay = False
        self._is_in_execution[arm_id] = False
        return None

    def _left_execute_callback(self, goal_handle):
        delay_result = self._handle_delay(goal_handle, "left")
        if delay_result is not None:
            return delay_result

        return self._goal_execution(goal_handle, "left")

    def _right_execute_callback(self, goal_handle):
        delay_result = self._handle_delay(goal_handle, "right")
        if delay_result is not None:
            return delay_result

        return self._goal_execution(goal_handle, "right")

    def _dual_execute_callback(self, goal_handle):
        delay_result = self._handle_delay(goal_handle, "dual")
        if delay_result is not None:
            return delay_result

        return self._goal_execution(goal_handle, "dual")

    def _set_robot_interface_and_execute(self, arm_id, task_config):
        move_mode = task_config["move_mode"]
        left_close = task_config["left_gripper_closed"]
        right_close = task_config["right_gripper_closed"]

        common.assert_value_in_list(move_mode, self._move_modes)

        if arm_id == "left":
            self.robot_interface.set_left_gripper_initial_state(left_close)
        elif arm_id == "right":
            self.robot_interface.set_right_gripper_initial_state(right_close)
        elif arm_id == "dual":
            self.robot_interface.set_dual_gripper_initial_state(left_close, right_close)
        else:
            raise KeyError(f"Arm id {arm_id} is not supported. Known ids are: left, right, dual")

        if "speed_mode" in task_config:
            self.set_arm_discount_factor(arm_id, task_config["speed_mode"])
        else:
            self.set_arm_discount_factor(arm_id, "normal")

        # if "stiffness_mode" in task_config:
        #     self.set_arm_joint_stiffness_mode(arm_id, task_config["stiffness_mode"])
        # else:
        #     self.set_arm_joint_stiffness_mode(arm_id, "normal")

        if move_mode == "waypoints":
            assert "trajectory_info" in task_config
            trajectory_info = task_config["trajectory_info"]
            assert "joint_positions" in trajectory_info and "time_from_start" in trajectory_info

            if self.robot_interface.execute_joint_trajectory(trajectory_info, arm_id):
                return ExecutionResult("succeed")

            return ExecutionResult("terminated")

        if move_mode == "reset":
            if self.robot_interface.reset_arm(arm_id):
                return ExecutionResult("succeed")

            return ExecutionResult("terminated")

        if arm_id == "left":
            rosbag_interface = self.rosbag_interface_left
            model_interface = self.model_interface_left
        elif arm_id == "right":
            rosbag_interface = self.rosbag_interface_right
            model_interface = self.model_interface_right
        elif arm_id == "dual":
            rosbag_interface = self.rosbag_interface_dual
            model_interface = self.model_interface_dual
        else:
            raise KeyError(f"Arm id {arm_id} is not supported. Known ids are: left, right, dual")

        if "smooth" in task_config and task_config["smooth"]:
            assert "step_length_array" in task_config and len(task_config["step_length_array"]) == 7
            smooth = True
            step_length_array = np.array(task_config["step_length_array"], dtype=float)
            self._logger.info(f"Action smoothing enabled with step lengths: {step_length_array}")
        else:
            smooth = False
            step_length_array = None

        if move_mode == "rosbag_only":
            if "rosbag_omit_last_nano_sec" in task_config:
                omit_last_nano_sec = task_config["rosbag_omit_last_nano_sec"]
            else:
                omit_last_nano_sec = 0

            current_pose = self.robot_interface.get_cartesian_pose_observation(arm_id)
            if not rosbag_interface.select_bag(
                arm_id, task_config["rosbag_file"], left_close, right_close, current_pose, omit_last_nano_sec
            ):
                return ExecutionResult("failed")

            self.robot_interface.set_rosbag_interface(arm_id, rosbag_interface)
            return self.robot_interface.start_bag_execution(arm_id, smooth, step_length_array)

        if move_mode == "model_first":
            if not model_interface.select_model(task_config["model_file"]):
                return ExecutionResult("failed")

            if "model_remedy" in task_config:
                model_remedy = task_config["model_remedy"]
                if "model_remedy_timeout" in task_config:
                    model_remedy_timeout = task_config["model_remedy_timeout"]
                else:
                    model_remedy_timeout = 5  # seconds
                self._logger.info(f"Model remedy enabled with '{model_remedy}' | timeout: {model_remedy_timeout}")
            else:
                model_remedy = None
                model_remedy_timeout = 0

            self.robot_interface.set_model_interface(arm_id, model_interface, model_remedy, model_remedy_timeout)
            execution_result = self.robot_interface.start_model_execution(arm_id, smooth, step_length_array)
            self.robot_interface.unset_model_interface(arm_id)
            return execution_result

    def set_arm_discount_factor(self, arm_id, speed_mode):
        common.assert_value_in_list(speed_mode, ["normal", "slow", "fast"])

        req = SetIntuitiveJointDiscountFactors.Request()
        if speed_mode == "fast":
            req.mode = SetIntuitiveJointDiscountFactors.Request.FAST
        elif speed_mode == "slow":
            req.mode = SetIntuitiveJointDiscountFactors.Request.ACCURATE
        else:
            req.mode = SetIntuitiveJointDiscountFactors.Request.NORMAL

        if arm_id == "left" or arm_id == "dual":
            if not self._left_arm_set_discount_client.wait_for_service(timeout_sec=2):
                raise RuntimeError("Left arm set discount server is not available")
            self._left_arm_set_discount_client.call_async(req)

        if arm_id == "right" or arm_id == "dual":
            while not self._right_arm_set_discount_client.wait_for_service(timeout_sec=2):
                raise RuntimeError("Right arm set discount server is not available")
            self._right_arm_set_discount_client.call_async(req)

        self.get_logger().info(f"🎲 Set {arm_id} arm discount level as '{speed_mode}'")

    def set_arm_joint_stiffness_mode(self, arm_id, stiffness_mode):
        common.assert_value_in_list(stiffness_mode, ["normal", "hard", "soft"])
        req = SetIntuitiveJointStiffness.Request()
        if stiffness_mode == "normal":
            req.mode = SetIntuitiveJointStiffness.Request.NORMAL
        elif stiffness_mode == "hard":
            req.mode = SetIntuitiveJointStiffness.Request.HARD
        else:
            req.mode = SetIntuitiveJointStiffness.Request.SOFT

        if arm_id == "left" or arm_id == "dual":
            if not self._left_arm_set_stiffness_client.wait_for_service(timeout_sec=2):
                raise RuntimeError("Left arm set stiffness server is not available")
            self._left_arm_set_stiffness_client.call_async(req)

        if arm_id == "right" or arm_id == "dual":
            if not self._right_arm_set_stiffness_client.wait_for_service(timeout_sec=2):
                raise RuntimeError("Right arm set stiffness server is not available")
            self._right_arm_set_stiffness_client.call_async(req)

        self.get_logger().info(f"🎲 Set {arm_id} arm stiffness mode as '{stiffness_mode}'")
