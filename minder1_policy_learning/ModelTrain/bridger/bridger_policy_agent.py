import collections
import glob
import numpy as np
import threading

import rclpy

from bridger.stochastic_interpolants import StochasticInterpolants
from bridger.bridger_interface import BridgerPolicyInterface
from mpl_tools import common
import os.path as osp

class BridgerPolicyAgent:
    def __init__(
        self,
        config_path,
    ):
        self._logger = rclpy.node.get_logger(f"bridger_policy_agent_{common.get_unique_tag()}")
        self.configs = common.load_omega_config(config_path)
        self.configs["bridger_pretrain"] = True
        self.model = StochasticInterpolants(configs=self.configs, device=None, run_id=None)
        self.model.load_prior_model()
        self.model.load_model()

        self.bridger_policy_interface = BridgerPolicyInterface(config_path)

        self.obs_deque = collections.deque(maxlen=self.configs["obs_horizon"])
        self.action_deque = collections.deque(maxlen=self.configs["action_horizon"])
        self.last_action = None

        self.obs_deque_lock = threading.Lock()
        self.action_deque_lock = threading.Lock()
        if "completeness_threshold" not in self.configs:
            self.task_completeness_threshold = 0.9
            common.print_warning(
                f"No completeness_threshold set in the model config, using default: {self.task_completeness_threshold}"
            )
        else:
            self.task_completeness_threshold = self.configs["completeness_threshold"]

    def get_action(self, observation):
        """Determines the next action based on the current observation and internal state.

        This method processes an incoming observation and returns an action to be taken.
        It first checks if there are pre-determined actions in `action_deque` that were
        previously calculated but not yet executed. If such actions exist, it retrieves
        the next one from the queue. If no actions are available, it updates the internal
        observation history (`obs_deque`) with the new observation and then uses the
        `policy_interface` to predict a sequence of future actions. These actions are
        added to `action_deque`, from which the next immediate action is popped and returned.

        Args:
            observation: The current observation from the environment to base the action on.

        Returns:
            tuple: A tuple containing:
                - list: The action to be performed, as determined by the policy.
                - float: The last element of the action list representing task completeness.
                - bool: A flag indicating whether the temporary observation storage needs to be cleared,
                        which is true only when the last action from `action_deque` is being returned.
        """
        observation = self.bridger_policy_interface.get_one_observation_from_frame(observation)

        if len(self.obs_deque) == 0:
            self.obs_deque.extend([observation] * self.configs["obs_horizon"])
        else:
            self.obs_deque.append(observation)

        if len(self.action_deque) > 0:
            action = self.action_deque.popleft()
            self._logger.info(f"Stored | Current task completeness: {action[-1]:.3f}")
            finished = action[-1] > self.task_completeness_threshold
            need_clear_obs_temp = len(self.action_deque) == 0
            if finished:
                self.reset()
            return action[:-1], finished, need_clear_obs_temp

        prediction = self.model.predict(self.obs_deque)
        prediction = self.bridger_policy_interface.get_unnormalized_action(prediction)
        for i in range(self.configs["action_horizon"]):
            action = prediction[i]
            self.action_deque.append(action)

        action = self.action_deque.popleft()
        self._logger.info(f"Predicted | Current task completeness: {action[-1]:.3f}")
        finished = action[-1] > self.task_completeness_threshold
        if finished:
            self.reset()
        return action[:-1], finished, False

    def reset(self):
        self.obs_deque.clear()
        self.action_deque.clear()

    def smooth_action_sequence(self, current_action, k=3):
        smoothed_array = []

        task_completeness_idx = len(self.last_action) - 1
        task_completeness_array = np.full((k,), current_action[-1])

        for i, pair in enumerate(zip(self.last_action, current_action)):
            if i == task_completeness_idx:
                continue
            smoothed = np.linspace(pair[0], pair[1], k)
            smoothed_array.append(smoothed)

        smoothed_array.append(task_completeness_array)

        smoothed_action = np.array(smoothed_array).transpose()
        return smoothed_action

    def get_prior_configs(self):
        shared_configs = common.load_omega_config("shared")
        train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
        train_folders = os.listdir(train_ws)
        prior_id = self.configs["prior_id"]
        if prior_id not in train_folders:
            common.print_warning(
                f"Given prior model folder '{prior_id}' is not in known train folders:\n {train_folders}")
            exit(-1)
        ckpt_load_path = osp.join(train_ws, prior_id, shared_configs["ckpt_dir_name"])
        config_load_path = glob.glob(osp.join(ckpt_load_path, "*.yaml"))
        assert len(config_load_path) == 1, common.print_error(
            f"There should be only 1 config file in {ckpt_load_path}")
        config_load_path = config_load_path[0]
        common.print_info(f"Found config {config_load_path} of which serves as source distribution")
        prior_config = common.load_omega_config(config_load_path)
        return prior_config