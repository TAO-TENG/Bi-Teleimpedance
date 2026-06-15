import collections
import threading

import rclpy

from dp.policy_interface import PolicyInterface

from mpl_tools import common


class DiffusionPolicyAgent:
    def __init__(
        self,
        config_name,
        ckpt_path,
    ):
        self._logger = rclpy.node.get_logger(f"dp_policy_agent_{common.get_unique_tag()}")
        self.configs = common.load_omega_config(config_name)
        if "completeness_threshold" not in self.configs:
            self.task_completeness_threshold = 0.9
            common.print_warning(
                f"No completeness_threshold set in the model config, using default: {self.task_completeness_threshold}"
            )
        else:
            self.task_completeness_threshold = self.configs["completeness_threshold"]

        self.policy_interface = PolicyInterface(self.configs, "")
        self.policy_interface.load(ckpt_path)

        self.obs_deque = collections.deque(maxlen=self.configs["obs_horizon"])
        self.action_deque = collections.deque(maxlen=self.configs["action_horizon"])
        self.last_action = None
        self.best_completeness_value = -1.0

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
        observation = self.policy_interface.get_one_observation_from_frame(observation)
        if self.configs["predict_mode"] == "include_prior_actions":
            obs_horizon = self.configs["traj_inpainting_params"]["obs_horizon"]
            action_horizon = self.configs["traj_inpainting_params"]["action_horizon"]
        elif self.configs["predict_mode"] == "classic":
            obs_horizon = self.configs["obs_horizon"]
            action_horizon = self.configs["action_horizon"]
        else:
            raise ValueError("The predict mode must either be classic or include_prior_actions!")
        if len(self.obs_deque) == 0:
            self.obs_deque.extend([observation] * obs_horizon)
        else:
            self.obs_deque.append(observation)

        if len(self.action_deque) > 0:
            action = self.action_deque.popleft()

            if action[-1] > self.best_completeness_value:
                self.best_completeness_value = action[-1]
            self._logger.info(f"TC | Best: {self.best_completeness_value:.2f} | Current: {action[-1]:.2f}")

            finished = action[-1] > self.task_completeness_threshold
            if finished:
                self.policy_interface.network.prior_actions = None
                self.reset()
            return action[:-1], finished

        prediction = self.policy_interface.predict(self.obs_deque)
        for i in range(action_horizon):
            action = prediction[i]
            self.action_deque.append(action)

        action = self.action_deque.popleft()

        if action[-1] > self.best_completeness_value:
            self.best_completeness_value = action[-1]
        self._logger.info(f"TC | Best: {self.best_completeness_value:.2f} | Current: {action[-1]:.2f}")

        finished = action[-1] > self.task_completeness_threshold
        if finished:
            self.policy_interface.network.prior_actions = None
            self.reset()
        return action[:-1], finished

    def reset(self):
        self.obs_deque.clear()
        self.action_deque.clear()
        self.best_completeness_value = -1.0
