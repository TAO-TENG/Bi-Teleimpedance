#!/usr/bin/env python3
import os
import glob
import click
import rclpy
from rclpy.executors import MultiThreadedExecutor

import numpy as np
import os.path as osp

from bridger.bridger_policy_agent import BridgerPolicyAgent

from minder1_main_control.robot_interface import RobotInterface

from mpl_tools import common


class MultiModelInterface:
    def __init__(self, model_id):
        self.shared_configs = common.load_omega_config("shared")

        model_work_dir = osp.join(
            osp.expanduser(self.shared_configs["workspace"]), self.shared_configs["model_dir_name"]
        )
        model_dirs = os.listdir(model_work_dir)
        assert len(model_dirs) > 0, common.print_error("Model dir can not be none")
        common.print_info(f"Found models in {model_dirs}")

        if model_id not in model_dirs:
            common.print_error(f"Model id {model_id} undefined")
            exit(-1)

        record = glob.glob(osp.join(model_work_dir, model_id, self.shared_configs["dataset_record_file"] + "*.md"))[0]
        if osp.isfile(record):
            with open(record, "r") as f:
                dataset_name = f.readline().strip()
        else:
            dataset_name = ""

        ckpt_dir = osp.join(model_work_dir, model_id, self.shared_configs["ckpt_dir_name"])
        ckpt_path = osp.join(ckpt_dir, "bridger_model.pt")
        config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))

        assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
        config_path = config_path[0]
        common.print_info(f"Using config from file {config_path}")

        if not osp.exists(ckpt_path):
            raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")

        self.bridger_agent = BridgerPolicyAgent(config_path)

        common.print_info(f"Created agent for {model_id} | {dataset_name}")

        # for model_dir in model_dirs:
        #     ckpt_dir = osp.join(model_work_dir, model_dir, self.shared_configs["ckpt_dir_name"])
        #     ckpt_path = osp.join(ckpt_dir, "bridger_model.pt")
        #     config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))
        #
        #     assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
        #     config_path = config_path[0]
        #     common.print_info(f"Using config from file {config_path}")
        #
        #     if not osp.exists(ckpt_path):
        #         raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")
        #
        #     self.bridger_agents.append(BridgerPolicyAgent(config_path))
        #
        # self.model_num = len(self.bridger_agents)
        # common.print_info(f"Multi-model interface Loaded {self.model_num} models")
        #
        # self.current_model_id = -1
        #
        # self.task_completeness_threshold = -0.0

    def get_action(self, observation):
        action, all_completed, need_clear_obs_temp = self.bridger_agent.get_action(observation)
        if all_completed:
            return None, True, True

        return action, False, need_clear_obs_temp
        # agent_responds = [(None, 1.0, False)] * self.model_num
        # for i, agent in enumerate(self.bridger_agents):
        #     if self.current_model_id >= 0:
        #         if i != self.current_model_id:
        #             continue
        #     action, task_completeness, need_clear_obs_temp = agent.get_action(observation)
        #     agent_responds[i] = (action, task_completeness, need_clear_obs_temp)
        #
        # task_completeness_values = [t[1] for t in agent_responds]
        # task_completeness_array = np.array(task_completeness_values)
        # model_id = np.argmin(task_completeness_array)
        #
        # all_complete = False
        #
        # if agent_responds[model_id][1] > self.task_completeness_threshold:
        #     all_complete = True
        #     self.current_model_id = -1
        #     return None, all_complete, True
        #
        # if self.current_model_id < 0:
        #     self.current_model_id = model_id
        #
        # return agent_responds[self.current_model_id][0], all_complete, agent_responds[self.current_model_id][-1]

@click.command()
@click.option("-i", "--model_id", type=str, default="", help="The id of the model to use.")
@click.option("--config_name", "-c", default="bridger_dual", type=str, help="Model specific config file's name.")
@click.option(
    "--left_close", "-lc", is_flag=True, default=False, help="Set this flag if left gripper is closed on start."
)
@click.option(
    "--right_close", "-rc", is_flag=True, default=False, help="Set this flag if right gripper is closed on start."
)
def main(model_id, config_name, left_close, right_close):
    rclpy.init(args=None)

    model_interface = MultiModelInterface(model_id)

    if "left" in config_name:
        arm_id = "left"
    elif "right" in config_name:
        arm_id = "right"
    else:
        arm_id = "dual"

    # shared_configs = common.load_omega_config("shared")
    # model_work_dir = osp.join(
    #     osp.expanduser(shared_configs["workspace"]), shared_configs["model_dir_name"]
    # )
    # config_path = osp.join(model_work_dir, model_id, shared_configs["ckpt_dir_name"],"bridger_"+model_id+".yaml")

    robot_interface = RobotInterface(config_name, arm_id)
    robot_interface.set_gripper_initial_state(left_close, right_close)
    robot_interface.set_model_interface(model_interface)

    robot_interface.start_model_execution()

    robot_interface.reset_arm()
    rclpy.shutdown()

if __name__ == "__main__":
    main()