#!/usr/bin/env python3
import signal
import threading
import rclpy
import traceback

from minder1_main_control.task_action_server import (
    TaskServer,
    TaskControlPanel,
)
from minder1_main_control.mission_interface import MissionController

from rclpy.executors import MultiThreadedExecutor

from mpl_tools import common


def main(args=None):
    try:
        rclpy.init(args=args)

        main_executor = MultiThreadedExecutor()

        task_server = TaskServer()
        mission_controller = MissionController()

        main_executor.add_node(task_server)
        main_executor.add_node(mission_controller)

        task_callbacks = [task_server.set_task_control_cmd]
        mission_context_callbacks = [mission_controller.set_mission_context]
        mission_control_callbacks = [mission_controller.set_mission_control_cmd]
        window = TaskControlPanel(task_callbacks, mission_context_callbacks, mission_control_callbacks)
        main_executor.add_node(window)

        shutdown_event = threading.Event()

        def spin_executor(executor):
            try:
                while not shutdown_event.is_set():
                    executor.spin_once()
            except Exception as e:
                common.print_error(f"Executor error: {e}\n{traceback.format_exc()}")
            finally:
                executor.shutdown()

        server_executor_thread = threading.Thread(target=spin_executor, args=(main_executor,))

        server_executor_thread.start()

        def signal_handler(sig, frame):
            shutdown_event.set()
            mission_controller.shutdown()
            task_server.shutdown()
            window.shutdown()
            rclpy.try_shutdown()

        signal.signal(signal.SIGINT, signal_handler)
        signal.signal(signal.SIGTERM, signal_handler)

        try:
            window.run()
        except Exception as e:
            common.print_error(f"Window encountered an error: {e}")

        server_executor_thread.join()

    except Exception as e:
        print(f"Main function encountered an error: {e}")


if __name__ == "__main__":
    main()
