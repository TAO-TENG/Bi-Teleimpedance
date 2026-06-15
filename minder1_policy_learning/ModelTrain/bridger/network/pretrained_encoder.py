import collections
import copy
import os

import numpy as np
import torch
import torch.nn as nn

from diffusers.optimization import get_scheduler
from diffusers.schedulers.scheduling_ddim import DDIMScheduler
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
from diffusers.training_utils import EMAModel
from dp.models import ConditionalUnet1D
from torch.nn.functional import mse_loss
from torch.utils.tensorboard import SummaryWriter
from tqdm.auto import tqdm

from dp.models import ImageEncoder, StateEncoder
from torch.nn import ModuleList

import mpl_tools.common as common
import mpl_tools.data_processing as data_processing


class PretrainedEncoder:
    def __init__(self, config_path, device, path):
        self.configs = common.load_omega_config(config_path)
        self.device = device

        self.net_module_dict = nn.ModuleDict()

        self.obs_dim = 0
        self._prepare_image_encoders()
        self._prepare_joint_position_encoders()
        self._prepare_ee_pose_encoders()
        self._prepare_ee_wrench_encoders()

        self._create_noise_prediction_network()
        # Exponential Moving Average of the model weights
        self.ema = EMAModel(parameters=self.net_module_dict.parameters(), power=0.75)
        self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)
        self.load(path)
        self.to_device()


    def _prepare_image_encoders(self):
        cameras_sequence = self.configs["cameras_sequence"]
        image_encoders = ModuleList()
        for _ in cameras_sequence:
            image_encoder = ImageEncoder(self.configs["image_output_size"], 3, self.configs["image_dropout_rate"])
            self.obs_dim += self.configs["image_output_size"]
            image_encoders.append(image_encoder)
        self.net_module_dict["image_encoder"] = image_encoders

    def _prepare_joint_position_encoders(self):
        self.net_module_dict["q_encoder"] = StateEncoder(
            self.configs["joint_position_input_size"],
            self.configs["joint_position_output_size"],
            dropout=self.configs["joint_position_dropout_rate"],
        )
        self.obs_dim += self.configs["joint_position_output_size"]

    def _prepare_ee_pose_encoders(self):
        self.net_module_dict["x_encoder"] = StateEncoder(
            self.configs["ee_poses_input_size"],
            self.configs["ee_poses_output_size"],
            hidden_size=128,
            dropout=self.configs["ee_poses_dropout_rate"],
        )
        self.obs_dim += self.configs["ee_poses_output_size"]

    def _prepare_ee_wrench_encoders(self):
        self.net_module_dict["w_encoder"] = StateEncoder(
            self.configs["ee_wrenches_input_size"],
            self.configs["ee_wrenches_output_size"],
            hidden_size=128,
            dropout=self.configs["ee_wrenches_dropout_rate"],
        )
        self.obs_dim += self.configs["ee_wrenches_output_size"]

    def _create_noise_prediction_network(self):
        assert self.obs_dim > 0
        noise_predict_net = ConditionalUnet1D(self.configs["action_dim"],
                                              self.obs_dim * self.configs["obs_horizon"])
        # the final arch has 2 parts: one for the state encoder and another for the noise prediction network
        self.net_module_dict["noise_prediction_net"] = noise_predict_net

    def to_device(self):
        self.net_module_dict.to(self.device)
        self.ema.to(self.device)
        self.ema_net_module_dict.to(self.device)

    def load(self, path):
        if not os.path.exists(path):
            raise FileNotFoundError
        basename = os.path.basename(path)
        dir_name = os.path.dirname(path)
        state_dict = torch.load(path, map_location=self.device)
        self.net_module_dict.load_state_dict(state_dict)
        if os.path.exists(os.path.join(dir_name, "ema_" + basename)):
            ema_state_dict = torch.load(os.path.join(dir_name, "ema_" + basename), map_location=self.device)
            self.ema_net_module_dict.load_state_dict(ema_state_dict)
        else:
            self.ema_net_module_dict.load_state_dict(state_dict)