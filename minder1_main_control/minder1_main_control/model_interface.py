#!/usr/bin/env python3
import os
import glob

import os.path as osp

from dp.policy_agent import DiffusionPolicyAgent

from mpl_tools import common

from bridger.bridger_policy_agent import BridgerPolicyAgent


class MultiModelInterface:
    def __init__(self, arm_id, logger):
        self.shared_configs = common.load_omega_config("shared")

        self.arm_id = arm_id
        self._logger = logger

        self.model_work_path = osp.expanduser(
            str(osp.join(self.shared_configs["workspace"], self.shared_configs["model_dir_name"]))
        )
        assert osp.exists(self.model_work_path), common.print_error(f"No model work path {self.model_work_path}")

        self._agents = {}

        self._target_agent = None
        self._load_all_models()

    def select_model(self, target_model_name):
        if target_model_name not in self._agents.keys():
            self._logger.error(f"Model name '{target_model_name}' not known")
            return False

        self._target_agent = self._agents[target_model_name]
        self._target_agent.reset()
        self._logger.info(f"✅ Agent for model {target_model_name} selected")
        return True

    def _load_all_models(self):
        model_dirs = os.listdir(self.model_work_path)

        for model_dir in model_dirs:
            if self.arm_id not in model_dir:
                continue

            self._load_one_model(model_dir)

        self.model_num = len(self._agents)
        self._logger.info(f"⏬ Multi-model interface loaded {self.model_num} models for {self.arm_id} arm")

    # def _load_one_model(self, model_dir):
    #     ckpt_dir = osp.join(self.model_work_path, model_dir, "ckpt")
    #     ckpt_path = osp.join(ckpt_dir, "last.ckpt")
    #     config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))
    #     assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
    #     config_path = config_path[0]
    #     common.print_info(f"Using config from file {config_path}")
    #
    #     if not osp.exists(ckpt_path):
    #         raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")
    #
    #     self._agents[model_dir] = DiffusionPolicyAgent(config_path, ckpt_path)

    def get_action(self, observation):
        assert len(self._agents) > 0
        if self._target_agent is None:
            raise ValueError("Target agent should not be none")

        action, all_completed, need_clear_obs_temp = self._target_agent.get_action(observation)

        if all_completed:
            self._target_agent = None
            return None, True, True

        return action, all_completed, need_clear_obs_temp

    def _load_one_model(self, model_dir):
        ckpt_dir = osp.join(self.model_work_path, model_dir, "ckpt")
        self._agents[model_dir] = self._create_agent(ckpt_dir)

    def _create_agent(self, ckpt_dir):
        config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))
        assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
        config_path = config_path[0]
        self._logger.info(f"Using config from file {config_path}")

        if osp.exists(osp.join(ckpt_dir, "last.ckpt")):
            ckpt_path = osp.join(ckpt_dir, "last.ckpt")
            return DiffusionPolicyAgent(config_path, ckpt_path)
        elif osp.exists(osp.join(ckpt_dir, "bridger_model.pt")):
            return BridgerPolicyAgent(config_path)
        else:
            raise FileNotFoundError(f"Model checkpoint in {ckpt_dir} not found")
