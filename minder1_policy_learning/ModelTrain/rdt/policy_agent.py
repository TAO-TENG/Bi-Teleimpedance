import collections
import torch

from scripts.minder1_inference import make_policy, load_lang_embeddings, get_images, get_joint_positions

from mpl_tools import common


class RDTAgent:
    def __init__(self):
        self.configs = common.load_omega_config("rdt")

        self.lang_embeddings = load_lang_embeddings(self.configs["lang_embeddings_path"])
        self.policy = make_policy(self.configs["config_path"])

        self.obs_deque = collections.deque(maxlen=self.configs["obs_horizon"])
        self.action_deque = collections.deque(maxlen=self.configs["action_horizon"])

    def predict(self):
        with torch.inference_mode():
            images = get_images(self.obs_deque)
            joint_positions = get_joint_positions(self.obs_deque)

            return self.policy.step(joint_positions, images, self.lang_embeddings).squeeze(0).cpu().numpy()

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

        if len(self.action_deque) > 0:
            action = self.action_deque.popleft()
            need_clear_obs_temp = len(self.action_deque) == 0
            return action, -1, need_clear_obs_temp

        rdt_obs = dict()
        rdt_obs["qpos"] = observation["joint_positions"]
        rdt_obs["images"] = {
            "cam_high": observation["camera_4"],
            "cam_right_wrist": observation["camera_2"],
            "cam_left_wrist": observation["camera_1"],
        }

        if len(self.obs_deque) == 0:
            self.obs_deque.extend([rdt_obs] * self.configs["obs_horizon"])
        else:
            self.obs_deque.append(rdt_obs)

        prediction = self.predict()
        for i in range(self.configs["action_horizon"]):
            action = prediction[i]
            self.action_deque.append(action)

        action = self.action_deque.popleft()
        return action, -1, False
