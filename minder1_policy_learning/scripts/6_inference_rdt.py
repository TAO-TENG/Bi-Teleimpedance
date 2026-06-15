#!/usr/bin/env python3
import rclpy
from rclpy.executors import MultiThreadedExecutor

import numpy as np

from minder1_policy_learning.robot_interface import RobotInterface
from rdt.policy_agent import RDTAgent

from mpl_tools import common


class MultiModelInterface:
    def __init__(self):
        self.configs = common.load_omega_config("rdt")

        self.agents = []
        self.agents.append(RDTAgent())

        self.model_num = len(self.agents)
        common.print_info(f"Multi-model interface Loaded {self.model_num} models")

        self.current_model_id = -1

        self.task_completeness_threshold = -0.5

    def get_action(self, observation):
        agent_responds = [(None, 1.0, False)] * self.model_num
        for i, agent in enumerate(self.agents):
            if self.current_model_id >= 0:
                if i != self.current_model_id:
                    continue
            action, task_completeness, need_clear_obs_temp = agent.get_action(observation)
            agent_responds[i] = (action, task_completeness, need_clear_obs_temp)

        task_completeness_values = [t[1] for t in agent_responds]
        task_completeness_array = np.array(task_completeness_values)
        model_id = np.argmin(task_completeness_array)

        all_complete = False

        if agent_responds[model_id][1] > self.task_completeness_threshold:
            all_complete = True
            self.current_model_id = -1
            return None, all_complete, True

        if self.current_model_id < 0:
            self.current_model_id = model_id

        return agent_responds[self.current_model_id][0], all_complete, agent_responds[self.current_model_id][-1]


def main(args=None):
    rclpy.init(args=args)
    # If num_threads is not given, all threads the cpu can provide will be used
    executor = MultiThreadedExecutor()

    model_interface = MultiModelInterface()
    robot_interface = RobotInterface("rdt", model_interface)
    executor.add_node(robot_interface)

    executor.spin()

    robot_interface.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
