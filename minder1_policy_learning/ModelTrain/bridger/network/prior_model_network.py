import copy
import os
import torch
import torch.nn as nn
from diffusers.schedulers.scheduling_ddim import DDIMScheduler
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
from diffusers.training_utils import EMAModel
from dp.models import ConditionalUnet1D
import glob
from dp.models import ImageEncoder, StateEncoder, iDP3Encoder
from torch.nn import ModuleList
import os.path as osp

import mpl_tools.common as common


class PriorModelNetwork:
    def __init__(self, config, device):
        """
        :param config:
        :param device:
        """
        self.configs = config
        self.device = device
        self.net_module_dict = nn.ModuleDict()

        self.obs_dim = 0
        self._prepare_image_encoders()
        self._prepare_joint_position_encoders()
        self._prepare_ee_pose_encoders()
        self._prepare_ee_wrench_encoders()
        if "point_clouds_sequence" in self.configs:
            self._prepare_point_cloud_encoders()
        self._create_noise_prediction_network()

        self.noise_scheduler = None
        self._create_noise_scheduler()

        self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)
        self.load()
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

    def _prepare_point_cloud_encoders(self):
        point_clouds_sequence = self.configs["point_clouds_sequence"]
        point_cloud_encoders = ModuleList()
        for _ in point_clouds_sequence:
            point_cloud_encoder = iDP3Encoder(
                n_output_channels=self.configs["point_cloud"]["n_output_channels"],
                num_points=self.configs["point_cloud"]["num_points"],
                use_pc_color=self.configs["point_cloud"]["use_pc_color"],
                pointnet_type=self.configs["point_cloud"]["pointnet_type"],
                point_downsample=self.configs["point_cloud"]["point_downsample"]
            )
            self.obs_dim += self.configs["point_cloud"]["n_output_channels"]
            point_cloud_encoders.append(point_cloud_encoder)
        self.net_module_dict["point_cloud_encoder"] = point_cloud_encoders

    def _create_noise_prediction_network(self):
        assert self.obs_dim > 0
        noise_predict_net = ConditionalUnet1D(self.configs["action_dim"], self.obs_dim * self.configs["obs_horizon"])
        # the final arch has 2 parts: one for the state encoder and another for the noise prediction network
        self.net_module_dict["noise_prediction_net"] = noise_predict_net

    def _create_noise_scheduler(self):
        if self.configs["use_ddim"]:
            print("Use DDIM")
            self.noise_scheduler = DDIMScheduler(
                num_train_timesteps=self.configs["num_diffusion_iters"],
                # the choice of beta schedule has big impact on performance
                # we found squared cosine works the best
                beta_schedule="squaredcos_cap_v2",
                # clip output to [-1,1] to improve stability
                clip_sample=True,
                # our network predicts noise (instead of denoised action)
                prediction_type="epsilon",
            )
        else:
            print("Use DDPM")
            self.noise_scheduler = DDPMScheduler(
                num_train_timesteps=self.configs["num_diffusion_iters"],
                beta_schedule="squaredcos_cap_v2",
                clip_sample=True,
                prediction_type="epsilon",
            )

    def to_device(self):
        self.net_module_dict.to(self.device)
        self.ema_net_module_dict.to(self.device)

    def load(self):
        shared_configs = common.load_omega_config("shared")
        train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
        train_folders = os.listdir(train_ws)
        prior_id = self.configs["prior_id"]
        if self.configs["prior_id"] not in train_folders:
            common.print_warning(
                f"Given prior model folder '{prior_id}' is not in known train folders:\n {train_folders}")
            exit(-1)
        path = osp.join(train_ws, self.configs["prior_id"], shared_configs["ckpt_dir_name"], "last.ckpt")
        if not os.path.exists(path):
            raise FileNotFoundError

        basename = os.path.basename(path)
        dir_name = os.path.dirname(path)

        state_dict = torch.load(path, map_location=self.device)
        self.net_module_dict["image_encoder"].load_state_dict(state_dict["image_encoder"])
        self.net_module_dict["q_encoder"].load_state_dict(state_dict["q_encoder"])
        self.net_module_dict["x_encoder"].load_state_dict(state_dict["x_encoder"])
        self.net_module_dict["w_encoder"].load_state_dict(state_dict["w_encoder"])
        self.net_module_dict["noise_prediction_net"].load_state_dict(state_dict["noise_prediction_net"])
        if "point_clouds_sequence" in self.configs:
            self.net_module_dict["point_cloud_encoder"].load_state_dict(state_dict["point_cloud_encoder"])
        self.net_module_dict.eval()

        if os.path.exists(os.path.join(dir_name, "ema_" + basename)):
            ema_state_dict = torch.load(os.path.join(dir_name, "ema_" + basename), map_location=self.device)
            self.ema_net_module_dict["image_encoder"].load_state_dict(ema_state_dict["ema_image_encoder"])
            self.ema_net_module_dict["q_encoder"].load_state_dict(ema_state_dict["ema_q_encoder"])
            self.ema_net_module_dict["x_encoder"].load_state_dict(ema_state_dict["ema_x_encoder"])
            self.ema_net_module_dict["w_encoder"].load_state_dict(ema_state_dict["ema_w_encoder"])
            self.ema_net_module_dict["noise_prediction_net"].load_state_dict(ema_state_dict["ema_noise_prediction_net"])
            if "point_clouds_sequence" in self.configs:
                self.ema_net_module_dict["point_cloud_encoder"].load_state_dict(ema_state_dict["ema_point_cloud_encoder"])
        else:
            self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)
        self.ema_net_module_dict.eval()

    def sample(self, obs_cond, batch_size):
        """Get unnormalized prior action

        :param obs_cond: (batch_size, obs_horizon * obs_dim)
        :param batch_size
        :return: unnormalized prior action
        """
        self.ema_net_module_dict.eval()

        with torch.no_grad():
            if self.configs["use_ddim"]:
                self.noise_scheduler.set_timesteps(self.configs["num_inference_iters"])
            else:
                self.noise_scheduler.set_timesteps(self.configs["num_diffusion_iters"])

            noisy_action = torch.randn(
                (batch_size, self.configs["predict_horizon"], self.configs["action_dim"]), device=self.device
            )
            for k in self.noise_scheduler.timesteps:
                time_step = torch.full((batch_size,), k, dtype=torch.int, device=self.device)
                # predict noise
                noise_predict = self.ema_net_module_dict["noise_prediction_net"](
                    sample=noisy_action, timestep=time_step, global_cond=obs_cond
                )
                # inverse diffusion step (remove noise)
                noisy_action = [
                    self.noise_scheduler.step(
                        model_output=noise_predict[i], timestep=k, sample=noisy_action[i]
                    ).prev_sample
                    for i in range(noise_predict.shape[0])
                ]
                noisy_action = torch.stack(noisy_action, dim=0)
        return noisy_action