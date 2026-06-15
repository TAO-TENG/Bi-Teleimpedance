import collections
import copy
import os

# from einops import reduce
import os.path as osp
import numpy as np
import torch
import torch.nn as nn

from diffusers.optimization import get_scheduler
from diffusers.schedulers.scheduling_ddim import DDIMScheduler
from diffusers.schedulers.scheduling_ddpm import DDPMScheduler
from diffusers.training_utils import EMAModel
# from vis_dataset import num_points

from dp.models import ConditionalUnet1D
from torch.nn.functional import mse_loss
from torch.utils.tensorboard import SummaryWriter
from tqdm.auto import tqdm

from dp.models import ImageEncoder, StateEncoder, iDP3Encoder
from torch.nn import ModuleList

import mpl_tools.common as common
import mpl_tools.data_processing as data_processing


class DiffusionPolicyNetwork:
    def __init__(self, configs, device, run_id=None, is_resumed=False):
        """

        :param configs:
        :param device:
        :param run_id: If run_id is None or an empty string, the network will work in evaluation mode. Otherwise,
                       It will be in training mode. In this case, it should be a non-empty string.
        """
        self.shared_configs = common.load_omega_config("shared")
        self.configs = configs

        assert self.configs["action_type"] in ["joint", "ee_pose", "joint_wrench", "ee_pose_wrench"]
        self.suffix = self.configs["action_type"]
        self.a_max = np.array(self.configs["action_max_" + self.suffix])
        self.a_min = np.array(self.configs["action_min_" + self.suffix])

        self.q_max = np.array(self.configs["joint_positions_max"])
        self.q_min = np.array(self.configs["joint_positions_min"])

        self.x_max = np.array(self.configs["ee_poses_max"])
        self.x_min = np.array(self.configs["ee_poses_min"])

        self.w_max = np.array(self.configs["ee_wrenches_max"])
        self.w_min = np.array(self.configs["ee_wrenches_min"])

        self.run_id = run_id

        if self.run_id is not None and self.run_id != "":
            self._is_training = True
            train_path = osp.join(
                osp.expanduser(self.shared_configs["workspace"]), self.shared_configs["train_dir_name"]
            )
            self.train_work_dir = osp.join(train_path, self.run_id)
            self.ckpt_save_path = osp.join(self.train_work_dir, self.shared_configs["ckpt_dir_name"])
            self.idx_file_path = osp.join(self.ckpt_save_path, "idx.txt")
        else:
            self._is_training = False

        self.is_resumed = is_resumed
        if self.is_resumed:
            self.last_epoch = self.load_epoch_idx()
            if self.last_epoch == 0:
                common.print_error("Cannot resume when last epoch is 0")
                exit(-1)
            if self.last_epoch >= self.configs['epochs']:
                common.print_error(f"Last epoch {self.last_epoch} should not be larger than {self.configs['epochs']}")
                exit(-1)
            common.print_info(f"Resumed from epoch {self.last_epoch}")
        else:
            self.last_epoch = 0

        self.writer = None
        self.wandb_logger = None
        if self._is_training and not self.configs["debug"]:
            self.writer = SummaryWriter(osp.join(self.train_work_dir, "runs"))
            self._prepare_wandb_logger()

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

        # Exponential Moving Average of the model weights
        self.ema = EMAModel(parameters=self.net_module_dict.parameters(), power=0.75)
        self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)

        # Standard ADAM optimizer
        self.optimizer = torch.optim.AdamW(
            params=self.net_module_dict.parameters(), lr=1e-4, weight_decay=self.configs["weight_decay"]
        )

        self.num_inference_iters = self.configs["num_inference_iters"]

        self.lr_scheduler = None
        self.to_device()
        self.prior_actions = None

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
                point_downsample=self.configs["point_cloud"]["point_downsample"],
            )
            self.obs_dim += self.configs["point_cloud"]["n_output_channels"]
            point_cloud_encoders.append(point_cloud_encoder)
        self.net_module_dict["point_cloud_encoder"] = point_cloud_encoders

    def _create_noise_prediction_network(self):
        assert self.obs_dim > 0
        noise_predict_net = ConditionalUnet1D(self.configs["action_dim_" + self.suffix], self.obs_dim * self.configs["obs_horizon"])
        # the final arch has 2 parts: one for the state encoder and another for the noise prediction network
        self.net_module_dict["noise_prediction_net"] = noise_predict_net

    def _create_noise_scheduler(self):
        if self.configs["use_ddim"]:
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
            self.noise_scheduler = DDPMScheduler(
                num_train_timesteps=self.configs["num_diffusion_iters"],
                beta_schedule="squaredcos_cap_v2",
                clip_sample=True,
                prediction_type="epsilon",
            )

    def _prepare_wandb_logger(self):
        if self.configs["use_wandb"]:
            wandb_config = {
                "project": self.configs["wandb_project_name"],
                "exp_name": self.run_id,
                "output_dir": self.train_work_dir,
                "is_resumed": self.is_resumed,
                "step": self.last_epoch,
            }
            self.wandb_logger = common.WandBLogger(wandb_config)
        else:
            common.print_info("Not using WanDB")

    def set_lr_scheduler(self, num_training_steps):
        # Cosine LR schedule with linear warmup
        self.lr_scheduler = get_scheduler(
            name="cosine",
            optimizer=self.optimizer,
            num_warmup_steps=500,
            num_training_steps=num_training_steps,
        )

    def to_device(self):
        self.net_module_dict.to(self.device)
        self.ema.to(self.device)
        self.ema_net_module_dict.to(self.device)

    def train(
        self,
        dataloader,
        eval_data,
    ):
        nets = self.net_module_dict
        nets.train()

        last_model_path = osp.join(self.ckpt_save_path, "last.ckpt")

        with tqdm(
            range(self.last_epoch, self.configs["epochs"]),
            desc="Epoch",
            initial=self.last_epoch,
            total=self.configs["epochs"],
        ) as tick_global:
            # epoch loop
            for epoch_idx in tick_global:
                epoch_idx += self.last_epoch
                # batch loop
                epoch_loss = list()
                with tqdm(dataloader, desc="Batch", leave=False) as epoch_data:
                    for batch_data in epoch_data:
                        loss_cpu = self._train_one_batch(batch_data, nets)
                        epoch_loss.append(loss_cpu)
                        epoch_data.set_postfix(loss=loss_cpu)

                tick_global.set_postfix(loss=np.mean(epoch_loss))

                if self.writer is not None:
                    self.writer.add_scalar("Loss", np.mean(epoch_loss), epoch_idx)

                if self.wandb_logger is not None:
                    self.wandb_logger.step()
                    self.wandb_logger.log({"Loss": np.mean(epoch_loss)})

                if epoch_idx % self.configs["save_freq"] == 0 and epoch_idx != 0:
                    model_path = osp.join(self.ckpt_save_path, f"model_epoch_{epoch_idx}.ckpt")
                    self.save(model_path)

                self.save(last_model_path)
                self.save_epoch_idx(epoch_idx)

                if eval_data is not None and epoch_idx % self.configs["save_freq"] == 0:
                    self.to_ema()
                    if self.configs["predict_mode"] == "include_prior_actions":
                        continue
                    self.ema_net_module_dict.eval()
                    _, mse, normalized_mse = self.eval(eval_data)

                    if self.writer is not None:
                        self.writer.add_scalar("Action_MSE", mse, epoch_idx)
                        self.writer.add_scalar("Normalized_MSE", normalized_mse, epoch_idx)

                    if self.wandb_logger is not None:
                        self.wandb_logger.log({"Action_MSE": mse})
                        self.wandb_logger.log({"Normalized_MSE": normalized_mse})
                    common.print_info(f"Evaluation Results: Action_MSE: {mse}, Normalized_MSE: {normalized_mse}")
                    self.ema_net_module_dict.train()

    def _train_one_batch(self, batch_data, nets):
        action = batch_data["control"].to(self.device)
        condition_action = action
        batch_size = action.shape[0]
        if self.configs["predict_mode"] == "include_prior_actions":
            obs_horizon = self.configs["traj_inpainting_params"]["obs_horizon"]
            condition_mask = torch.zeros_like(action, dtype=bool)
            condition_mask[:, : self.configs["traj_inpainting_params"]["prior_action_horizon"], :] = True
        elif self.configs["predict_mode"] == "classic":
            obs_horizon = self.configs["obs_horizon"]
            condition_mask = torch.zeros_like(action, dtype=bool)
        else:
            raise ValueError("The predict mode must either be classic or include_prior_actions!")
        features = []
        if "joint_positions" in batch_data.keys():
            joint_position_obs = batch_data["joint_positions"][:, : obs_horizon].to(self.device)
            joint_position_features = nets["q_encoder"](joint_position_obs.flatten(end_dim=1))
            joint_position_features = joint_position_features.reshape(*joint_position_obs.shape[:2], -1)
            features.append(joint_position_features)

        if "ee_poses" in batch_data.keys():
            ee_pose_obs = batch_data["ee_poses"][:, : obs_horizon].to(self.device)
            ee_pose_features = nets["x_encoder"](ee_pose_obs.flatten(end_dim=1))
            ee_pose_features = ee_pose_features.reshape(*ee_pose_obs.shape[:2], -1)
            features.append(ee_pose_features)

        if "ee_wrenches" in batch_data.keys():
            ee_wrench_obs = batch_data["ee_wrenches"][:, : obs_horizon].to(self.device)
            ee_wrench_features = nets["w_encoder"](ee_wrench_obs.flatten(end_dim=1))
            ee_wrench_features = ee_wrench_features.reshape(*ee_wrench_obs.shape[:2], -1)
            features.append(ee_wrench_features)

        if "images" in batch_data.keys():
            image_obs = batch_data["images"][:, : obs_horizon].to(self.device)

            # For each image in images, its shape is [batch_size, obs_horizon, C, H, W]
            images = [image_obs[:, :, i] for i in range(image_obs.shape[2])]
            image_features = [nets["image_encoder"][i](image.flatten(end_dim=1)) for i, image in enumerate(images)]
            image_features = torch.stack(image_features, dim=2)
            image_features = image_features.reshape(*image_obs.shape[:2], -1)
            features.append(image_features)

        if "point_clouds" in batch_data.keys():
            if "point_clouds_sequence" in self.configs:
                pc_obs = batch_data["point_clouds"][:, : obs_horizon].to(self.device)
                # For each point_cloud in point_clouds, its shape is [batch_size, obs_horizon, point_nums, C]
                point_clouds = [pc_obs[:, :, i] for i in range(pc_obs.shape[2])]
                pc_features = [
                    nets["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1))
                    for i, point_cloud in enumerate(point_clouds)
                ]
                pc_features = torch.stack(pc_features, dim=2)
                pc_features = pc_features.reshape(*pc_obs.shape[:2], -1)
                features.append(pc_features)

        # (batch_size, obs_horizon * obs_dim)
        obs_features = torch.cat(features, dim=-1)
        obs_cond = obs_features.flatten(start_dim=1)

        noise = torch.randn(action.shape, device=self.device)

        # sample a diffusion iteration for each data point
        time_steps = torch.randint(
            0,
            self.noise_scheduler.config.num_train_timesteps,
            (batch_size,),
            device=self.device,
        ).long()

        # add noise to the clean images according to the noise magnitude at each diffusion iteration
        # (this is the forward diffusion process)
        noisy_actions = self.noise_scheduler.add_noise(action, noise, time_steps)
        # predict the noise residual

        #Apply conditioning: Fix the known part (first 'prior action horizon' steps)
        noisy_actions[condition_mask] = condition_action[condition_mask]

        noisy_actions.requires_grad_(True)
        loss_mask = ~condition_mask

        noise_prediction_net = nets["noise_prediction_net"](noisy_actions, time_steps, global_cond=obs_cond)

        # EBM-diffusion
        if self.configs["train_energy"]:
            energy = 0.5 * (noise_prediction_net ** 2).sum(dim=(1, 2))
            eps_pred = torch.autograd.grad(energy.sum(), noisy_actions, create_graph=True)[0]
            noise_prediction_net = eps_pred

        # L2 loss
        loss = nn.functional.mse_loss(noise_prediction_net, noise, reduction= "none")
        loss = loss * loss_mask.type(loss.dtype)
        # loss = reduce(loss, 'b ... -> b (...)', 'mean')
        loss = loss.mean()

        # optimize
        loss.backward()
        self.optimizer.step()
        self.optimizer.zero_grad()
        # step lr scheduler every batch
        # this is different from standard pytorch behavior
        self.lr_scheduler.step()

        # update Exponential Moving Average of the model weights
        self.ema.step(nets.parameters())

        loss_cpu = loss.item()
        return loss_cpu

    def eval(self, obs):
        """

        :param obs: A dict containing 5 keys: control, joint_positions, ee_poses, ee_wrenches, and images.
                    For control and joint_positions, their values are (n_episode, action_dim) ndarray;
                    For images, its value is a (n_episode,) ndarray.
                    ⚠ All values are normalized.
        :return:
        """
        if "point_clouds_sequence" in self.configs:
            obs_list = [
                {"joint_positions": q, "ee_poses": x, "ee_wrenches": w, "images": i, "point_clouds": p}
                for q, x, w, i, p in zip(
                    obs["joint_positions"], obs["ee_poses"], obs["ee_wrenches"], obs["images"], obs["point_clouds"]
                )
            ]
        else:
            obs_list = [
                {"joint_positions": q, "ee_poses": x, "ee_wrenches": w, "images": i}
                for q, x, w, i in zip(obs["joint_positions"], obs["ee_poses"], obs["ee_wrenches"], obs["images"])
            ]

        obs_deque = collections.deque([obs_list[0]] * self.configs["obs_horizon"], maxlen=self.configs["obs_horizon"])

        unnormalized_action_predictions = []
        i = 0
        while i < len(obs_list) - self.configs["action_horizon"]:
            unnormalized_action_predict = self.forward(obs_deque)
            for j in range(self.configs["action_horizon"]):
                unnormalized_action_predictions.append(unnormalized_action_predict[j])
                obs_deque.append(obs_list[i + j])
            i += self.configs["action_horizon"]

        unnormalized_action_predictions = np.array(unnormalized_action_predictions)

        action_gt = np.array(obs["control"])
        unnormalized_action_gt = data_processing.undo_normalize_array(action_gt, self.a_min, self.a_max)

        mse = mse_loss(
            torch.tensor(unnormalized_action_predictions),
            torch.tensor(unnormalized_action_gt[: len(unnormalized_action_predictions)]),
        )

        normalized_action_predictions = data_processing.normalize_array(
            unnormalized_action_predictions, self.a_min, self.a_max
        )

        normalized_mse = mse_loss(
            torch.tensor(normalized_action_predictions),
            torch.tensor(action_gt[: len(unnormalized_action_predictions)]),
        )
        return unnormalized_action_predictions, mse, normalized_mse

    def to_ema(self):
        # Weights of the EMA model is used for inference
        self.ema.copy_to(self.ema_net_module_dict.parameters())

    def load(self, path):
        basename = os.path.basename(path)
        dir_name = os.path.dirname(path)

        state_dict = torch.load(path, map_location=self.device, weights_only=True)
        # rename model keys for backward compatibility

        if self._is_training:
            # self.net_module_dict.load_state_dict(state_dict)
            self.net_module_dict["image_encoder"].load_state_dict(state_dict["image_encoder"])
            self.net_module_dict["q_encoder"].load_state_dict(state_dict["q_encoder"])
            self.net_module_dict["x_encoder"].load_state_dict(state_dict["x_encoder"])
            self.net_module_dict["w_encoder"].load_state_dict(state_dict["w_encoder"])
            self.net_module_dict["noise_prediction_net"].load_state_dict(state_dict["noise_prediction_net"])
            if "point_clouds_sequence" in self.configs:
                try:
                    self.net_module_dict["point_cloud_encoder"].load_state_dict(state_dict["point_cloud_encoder"])
                except KeyError:
                    print("Key 'point_cloud_encoder' not found in checkpoint state_dict")

        if os.path.exists(os.path.join(dir_name, "ema_" + basename)):
            ema_state_dict = torch.load(
                os.path.join(dir_name, "ema_" + basename), map_location=self.device, weights_only=True
            )
            # self.ema_net_module_dict.load_state_dict(ema_state_dict)
            self.ema_net_module_dict["image_encoder"].load_state_dict(ema_state_dict["ema_image_encoder"])
            self.ema_net_module_dict["q_encoder"].load_state_dict(ema_state_dict["ema_q_encoder"])
            self.ema_net_module_dict["x_encoder"].load_state_dict(ema_state_dict["ema_x_encoder"])
            self.ema_net_module_dict["w_encoder"].load_state_dict(ema_state_dict["ema_w_encoder"])
            self.ema_net_module_dict["noise_prediction_net"].load_state_dict(ema_state_dict["ema_noise_prediction_net"])
            if "point_clouds_sequence" in self.configs:
                try:
                    self.ema_net_module_dict["point_cloud_encoder"].load_state_dict(
                        ema_state_dict["ema_point_cloud_encoder"]
                    )
                except KeyError:
                    print("Key 'point_cloud_encoder' not found in checkpoint ema_state_dict")
        else:
            # self.ema_net_module_dict.load_state_dict(state_dict)
            self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)

    def save(self, path):
        dir_name = os.path.dirname(path)
        basename = os.path.basename(path)
        if not os.path.exists(dir_name):
            os.makedirs(dir_name)
        self.to_ema()
        # torch.save(self.ema_net_module_dict.state_dict(), os.path.join(dir_name, "ema_" + basename))
        # torch.save(self.net_module_dict.state_dict(), path)
        torch.save(
            {
                "ema_image_encoder": self.ema_net_module_dict["image_encoder"].state_dict(),
                "ema_q_encoder": self.ema_net_module_dict["q_encoder"].state_dict(),
                "ema_x_encoder": self.ema_net_module_dict["x_encoder"].state_dict(),
                "ema_w_encoder": self.ema_net_module_dict["w_encoder"].state_dict(),
                "ema_point_cloud_encoder": self.ema_net_module_dict["point_cloud_encoder"].state_dict()
                if "point_clouds_sequence" in self.configs
                else None,
                "ema_noise_prediction_net": self.ema_net_module_dict["noise_prediction_net"].state_dict(),
            },
            os.path.join(dir_name, "ema_" + basename),
        )

        torch.save(
            {
                "image_encoder": self.net_module_dict["image_encoder"].state_dict(),
                "q_encoder": self.net_module_dict["q_encoder"].state_dict(),
                "x_encoder": self.net_module_dict["x_encoder"].state_dict(),
                "w_encoder": self.net_module_dict["w_encoder"].state_dict(),
                "point_cloud_encoder": self.net_module_dict["point_cloud_encoder"].state_dict()
                if "point_clouds_sequence" in self.configs
                else None,
                "noise_prediction_net": self.net_module_dict["noise_prediction_net"].state_dict(),
            },
            path,
        )

    def save_epoch_idx(self, epoch_idx):
        with open(self.idx_file_path, "w") as f:
            f.write(f"{epoch_idx}")

    def load_epoch_idx(self):
        if not osp.exists(self.idx_file_path):
            return 0

        with open(self.idx_file_path, "r") as f:
            return int(f.readline())

    def get_sample(self, obs_deque, data_key):
        """
        :param obs_deque: A deque whose element(s) are dict: {'joint_positions': , 'images': }
        :param data_key: joint_positions or images
        :return:
        """
        # We assume the sample has been normalized
        sample = np.stack([x[data_key] for x in obs_deque], axis=0)
        if self._is_training:
            return torch.from_numpy(sample).to(self.device, dtype=torch.float32).unsqueeze(0)
        else:
            return torch.from_numpy(sample).to(self.device, dtype=torch.float32).unsqueeze(0) \
                if data_key == "images" or data_key == "point_clouds" \
                else torch.from_numpy(sample).to(self.device, dtype=torch.float32)

    def _get_sample(self, obs_deque, data_key):
        """
        :param obs_deque: A deque whose element(s) are dict: {'joint_positions': , 'images': }
        :param data_key: joint_positions or images
        :return:
        """
        # We assume the sample has been normalized
        sample = np.stack([x[data_key] for x in obs_deque], axis=0)
        if self._is_training:
            return torch.from_numpy(sample).to(self.device, dtype=torch.float32).unsqueeze(0)
        else:
            return torch.from_numpy(sample).to(self.device, dtype=torch.float32).unsqueeze(0) \
                if data_key == "images" or data_key == "point_clouds" \
                else torch.from_numpy(sample).to(self.device, dtype=torch.float32)

    @torch.no_grad()
    def encode_features(self, obs_deque):
        """Get encoded features
                :param obs_deque: A deque whose element(s) are dict: {'joint_positions': , 'images': }
                :return: [1, feature_dim]
        """
        self.ema_net_module_dict.eval()
        with torch.no_grad():
            features = []
            joint_position_samples = self._get_sample(obs_deque, "joint_positions")
            q_features = self.ema_net_module_dict["q_encoder"](joint_position_samples.flatten(end_dim=1))
            q_features = q_features.reshape(*joint_position_samples.shape[:2], -1)
            features.append(q_features)

            ee_pose_samples = self._get_sample(obs_deque, "ee_poses")
            x_features = self.ema_net_module_dict["x_encoder"](ee_pose_samples.flatten(end_dim=1))
            x_features = x_features.reshape(*ee_pose_samples.shape[:2], -1)
            features.append(x_features)

            ee_wrench_samples = self._get_sample(obs_deque, "ee_wrenches")
            w_features = self.ema_net_module_dict["w_encoder"](ee_wrench_samples.flatten(end_dim=1))
            w_features = w_features.reshape(*ee_wrench_samples.shape[:2], -1)
            features.append(w_features)

            image_samples = self._get_sample(obs_deque, "images")
            images = [image_samples[:, :, i] for i in range(image_samples.shape[2])]  # [1, obs_horizon, M, C, H, W]
            image_features = [
                self.ema_net_module_dict["image_encoder"][i](image.flatten(end_dim=1)) for i, image in enumerate(images)
            ]
            image_features = torch.stack(image_features, dim=2)
            image_features = image_features.reshape(*image_samples.shape[:2], -1)
            features.append(image_features)

            if "point_clouds_sequence" in self.configs:
                point_cloud_samples = self._get_sample(obs_deque, "point_clouds")
                point_clouds = [
                    point_cloud_samples[:, :, i] for i in range(point_cloud_samples.shape[2])
                ]  # [1, obs_horizon, M, N, C]
                pc_features = [
                    self.ema_net_module_dict["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1))
                    for i, point_cloud in enumerate(point_clouds)
                ]
                pc_features = torch.stack(pc_features, dim=2)
                pc_features = pc_features.reshape(*point_cloud_samples.shape[:2], -1)
                features.append(pc_features)

            obs_features = torch.cat(features, dim=-1)
            obs_cond = obs_features.flatten(start_dim=1)
        return obs_cond

    def forward(self, obs_deque):
        """Get unnormalized action

        :param obs_deque:
        :return:
        """
        self.ema_net_module_dict.eval()

        with torch.no_grad():
            features = []
            joint_position_samples = self._get_sample(obs_deque, "joint_positions")
            q_features = self.ema_net_module_dict["q_encoder"](joint_position_samples.flatten(end_dim=1))
            q_features = q_features.reshape(*joint_position_samples.shape[:2], -1)
            features.append(q_features)

            ee_pose_samples = self._get_sample(obs_deque, "ee_poses")
            x_features = self.ema_net_module_dict["x_encoder"](ee_pose_samples.flatten(end_dim=1))
            x_features = x_features.reshape(*ee_pose_samples.shape[:2], -1)
            features.append(x_features)

            ee_wrench_samples = self._get_sample(obs_deque, "ee_wrenches")
            w_features = self.ema_net_module_dict["w_encoder"](ee_wrench_samples.flatten(end_dim=1))
            w_features = w_features.reshape(*ee_wrench_samples.shape[:2], -1)
            features.append(w_features)

            image_samples = self._get_sample(obs_deque, "images")
            images = [image_samples[:, :, i] for i in range(image_samples.shape[2])]  # [1, obs_horizon, M, C, H, W]
            image_features = [
                self.ema_net_module_dict["image_encoder"][i](image.flatten(end_dim=1)) for i, image in enumerate(images)
            ]
            image_features = torch.stack(image_features, dim=2)
            image_features = image_features.reshape(*image_samples.shape[:2], -1)
            features.append(image_features)

            if "point_clouds_sequence" in self.configs:
                point_cloud_samples = self._get_sample(obs_deque, "point_clouds")
                point_clouds = [
                    point_cloud_samples[:, :, i] for i in range(point_cloud_samples.shape[2])
                ]  # [1, obs_horizon, M, N, C]
                pc_features = [
                    self.ema_net_module_dict["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1))
                    for i, point_cloud in enumerate(point_clouds)
                ]
                pc_features = torch.stack(pc_features, dim=2)
                pc_features = pc_features.reshape(*point_cloud_samples.shape[:2], -1)
                features.append(pc_features)

            obs_features = torch.cat(features, dim=-1)
            obs_cond = obs_features.flatten(start_dim=1)

            # Initialize the predict horizon and mask for inpainting
            if self.configs["predict_mode"] == "include_prior_actions":
                predict_horizon = self.configs["traj_inpainting_params"]["predict_horizon"]
                condition_mask = torch.zeros((1, predict_horizon, self.configs["action_dim_" + self.suffix]), dtype=bool)
                condition_mask[:, : self.configs["traj_inpainting_params"]["prior_action_horizon"]] = True
                start = self.configs["traj_inpainting_params"]["prior_action_horizon"]
                end = self.configs["traj_inpainting_params"]["prior_action_horizon"] + self.configs["traj_inpainting_params"]["action_horizon"]
            elif self.configs["predict_mode"] == "classic":
                predict_horizon = self.configs["predict_horizon"]
                start = 0
                end = self.configs["action_horizon"]
            else:
                raise ValueError("The predict mode must either be classic or include_prior_actions!")

            noisy_action = torch.randn(
                (1, predict_horizon, self.configs["action_dim_" + self.suffix]), device=self.device
            )
            # Initialize the prior actions for inpainting
            if self.configs["predict_mode"] == "include_prior_actions":
                if self.prior_actions is None:
                    if self.configs["model_class"] == "dp_dual":
                        fake_prior_action = torch.zeros((1,1,17), dtype =torch.float32)
                    elif self.configs["model_class"] == "dp_left" or self.configs["model_class"] == "dp_right":
                        fake_prior_action = torch.zeros((1, 1, 9), dtype=torch.float32)
                    else:
                        raise ValueError("The model class must either be dp_dual, dp_left or dp_right!")
                    fake_prior_action[:,:,:-1] = joint_position_samples[:, -1, :]
                    fake_prior_action[:, :, -1] = -1.0
                    self.prior_actions = fake_prior_action.repeat(
                        1, self.configs["traj_inpainting_params"]["predict_horizon"], 1
                    ).to(self.device, dtype=torch.float32)
                noisy_action[condition_mask] = self.prior_actions[~condition_mask]

            if self.configs["use_ddim"]:
                self.noise_scheduler.set_timesteps(self.configs["num_inference_iters"])
            else:
                self.noise_scheduler.set_timesteps(self.configs["num_diffusion_iters"])

            for k in self.noise_scheduler.timesteps:
                # predict noise
                # EBM-diffusion
                if self.configs["train_energy"]:
                    with torch.enable_grad():
                        noisy_action_req = noisy_action.detach().requires_grad_(True)
                        f = self.ema_net_module_dict["noise_prediction_net"](
                            sample=noisy_action_req, timestep=k, global_cond=obs_cond)
                        Energy = 0.5 * (f ** 2).sum(dim=(1, 2))
                        noise_predict = torch.autograd.grad(Energy.sum(), noisy_action_req, create_graph=False)[0]
                else:
                    noise_predict = self.ema_net_module_dict["noise_prediction_net"](
                        sample=noisy_action, timestep=k, global_cond=obs_cond
                    )
                # inverse diffusion step (remove noise)
                noisy_action = self.noise_scheduler.step(
                    model_output=noise_predict, timestep=k, sample=noisy_action
                ).prev_sample
                if self.configs["predict_mode"] == "include_prior_actions":
                    noisy_action[condition_mask] = self.prior_actions[~condition_mask]

        # set the prior actions for the next forward step
        if self.configs["predict_mode"] == "include_prior_actions":
            self.prior_actions = noisy_action

        noisy_action = noisy_action.detach().to("cpu").numpy()[0]
        action_predict = data_processing.undo_normalize_array(noisy_action, self.a_min, self.a_max)
        action_predict = action_predict[start:end, :]

        return action_predict

    def predict_x0_from_xt(self, xt, t, obs_cond, eps):
        """
        predict x0 from the current sample xt conditioned on t and obs_cond
        Args:
            xt: the current sample [B, action_horizon, action_dim]
            t: current time step [B]
            obs_cond: observation condition [B, obs_feature_dim]
            eps: predicted noise
        Returns:
            x0_pred: predicted x0
        """
        alpha_t = self.noise_scheduler.alphas_cumprod[t]
        sqrt_alpha_t = alpha_t.sqrt()
        sqrt_one_minus_alpha_t = torch.sqrt(1.0 - alpha_t)

        x0_pred = (xt - sqrt_one_minus_alpha_t * eps) / sqrt_alpha_t
        return x0_pred

    def predict_x0_from_xt(self, xt, t, obs_cond):
        """
        predict x0 from the current sample xt conditioned on t and obs_cond
        Args:
            xt: the current sample [B, action_horizon, action_dim]
            t: current time step [B]
            obs_cond: observation condition [B, obs_feature_dim]
        Returns:
            x0_pred: predicted x0
        """
        alpha_t = self.noise_scheduler.alphas_cumprod[t]
        sqrt_alpha_t = alpha_t.sqrt()
        sqrt_one_minus_alpha_t = torch.sqrt(1.0 - alpha_t)

        if self.configs["train_energy"]:
            with torch.enable_grad():
                xt_req = xt.detach().requires_grad_(True)
                f = self.ema_net_module_dict["noise_prediction_net"](
                    sample=xt_req, timestep=t, global_cond=obs_cond)
                Energy = 0.5 * (f ** 2).sum(dim=(1, 2))
                eps = torch.autograd.grad(Energy.sum(), xt_req, create_graph=False)[0]
        else:
            eps = self.ema_net_module_dict["noise_prediction_net"](
                sample=xt, timestep=t, global_cond=obs_cond
            )
        x0_pred = (xt - sqrt_one_minus_alpha_t * eps) / sqrt_alpha_t

        return x0_pred, eps


    def combined_energy_function(self, xt, t, obs_cond, guidance_function, guidance_scale=1.0):
        """
        combined_energy：E_total = E_diffusion + λ * (-X(x0))

        Args:
            xt: current sample [B, action_horizon, action_dim]
            t: current time step [B]
            obs_cond: condition [B, obs_feature_dim]
            guidance_function: guidance function(x) -> value, by default, the higher value corresponds to lower energy
            guidance_scale: the scale factor of guidance function

        Returns:
            total_energy: total energy (scalar)
            eps_pred: predicted noise
        """
        with torch.enable_grad():
            xt_req = xt.detach().requires_grad_(True)

            # 1. the energy from diffusion model
            f = self.ema_net_module_dict["noise_prediction_net"](
                sample=xt_req, timestep=t, global_cond=obs_cond)
            E_diffusion = 0.5 * (f ** 2).sum(dim=(1, 2))

            # 2. predict x0
            alpha_t = self.noise_scheduler.alphas_cumprod[t]
            sqrt_alpha_t = alpha_t.sqrt()
            sqrt_one_minus_alpha_t = torch.sqrt(1.0 - alpha_t)

            eps = torch.autograd.grad(E_diffusion.sum(), xt_req, create_graph=True, retain_graph=True)[0]
            x0_pred = (xt - sqrt_one_minus_alpha_t * eps) / sqrt_alpha_t

            # 3. the energy from guidance function
            guidance_values = guidance_function(x0_pred) # [B]
            E_guidance = -guidance_values

            # 4. combine the energy
            total_energy = E_diffusion + E_guidance * guidance_scale

        return total_energy, eps, x0_pred

    def mala_gradient_function(self, xt, t, obs_cond, guidance_function, guidance_scale=1.0):
        """
         the gradient function need by MALA：return (energy, gradient)

         Returns:
             total_energy:
             gradient: ∇_{xt} E_total, the gradient as regard to xt
        """

        with torch.enable_grad():
            xt_req = xt.detach().requires_grad_(True)

            # calculate combined energy
            total_energy, _, _ = self.combined_energy_function(
                xt_req, t, obs_cond, guidance_function, guidance_scale
            )

            # calculate the gradient
            gradient = torch.autograd.grad(
                total_energy.sum(),
                xt_req,
                create_graph=False
            )[0]

        # the rules of MALA：return the negative energy and gradient
        return -total_energy, -gradient

    def forward_with_mala_guidance(
        self,
        obs_deque,
        guidance_function,
        guidance_scale=1.0,
        la_steps=20,
        la_step_size_scale=0.035
    ):
        """
        sampling process with mala and guidance fuction

        Args:
            obs_deque: [1, obs_dim]
            guidance_scale: scalar
            guidance_function: guidance function(x) -> value,
                               by default, the higher value corresponds to lower energy
            la_steps: the iteration steps in each diffusion step
            la_step_size_scale: Langevin step size scale

        Returns:
            noisy_action: sampled x0, [B, action_dim, horizon]
        """
        assert(self.configs["train_energy"])
        assert(self.configs["predict_mode"] == "classic")
        self.ema_net_module_dict.eval()
        with torch.no_grad():
            obs_cond = self.encode_features(obs_deque)
            B = obs_cond.shape[0]

            # Initialize the predict horizon and mask for inpainting
            predict_horizon = self.configs["predict_horizon"]
            start = 0
            end = self.configs["action_horizon"]

            # Initialize the xt
            noisy_action = torch.randn(
                (1, predict_horizon, self.configs["action_dim_" + self.suffix]), device=self.device
            )

            if self.configs["use_ddim"]:
                self.noise_scheduler.set_timesteps(self.configs["num_inference_iters"])
            else:
                self.noise_scheduler.set_timesteps(self.configs["num_diffusion_iters"])

            # Diffusion iteration
            for idx, k in enumerate(self.noise_scheduler.timesteps):
                # calculate the current Langevin step size
                beta_t = self.noise_scheduler.betas
                ss = beta_t * la_step_size_scale
                std = torch.sqrt(2 * ss)

                # Initialize old energy and gradient
                e_old, grad_old = self.mala_gradient_function(
                    noisy_action, k, obs_cond, guidance_function, guidance_scale
                )

                if k < 0.5 * (self.noise_scheduler.timesteps):
                    # MALA iteration process
                    for la_iter in range(la_steps):
                        # 1. propose new sample
                        noise = torch.randn_like(noisy_action) * std
                        x_proposal = noisy_action + grad_old * ss + noise
                        # 2. calculate new energy and gradient
                        e_new, grad_new = self.mala_gradient_function(
                            x_proposal, k, obs_cond, guidance_function,guidance_scale
                        )
                        # 3. calculate the transfer probability
                        diff_forward = x_proposal - noisy_action - ss * grad_old
                        log_q_xprime_given_x = -0.5 * (diff_forward ** 2).sum() / (ss**2)
                        diff_backward = noisy_action - x_proposal - ss * grad_new
                        log_q_x_given_xprime = -0.5 * (diff_backward ** 2).sum() / (ss**2)

                        log_alpha = (
                                e_new - e_old +  # energy difference
                                log_q_x_given_xprime -  # backward transfer probability
                                log_q_xprime_given_x  # forward transfer probability
                        )
                        # 4. accept or reject
                        log_u = torch.log(torch.rand(1, device=noisy_action.device))
                        if log_u < log_alpha.detach():
                            # accept the proposal
                            noisy_action = x_proposal
                            e_old = e_new
                            grad_old = grad_new
                # reverse sample
                with torch.enable_grad():
                    noisy_action_req = noisy_action.detach().requires_grad_(True)
                    f = self.ema_net_module_dict["noise_prediction_net"](
                        sample=noisy_action_req, timestep=k, global_cond=obs_cond)
                    Energy = 0.5 * (f ** 2).sum(dim=(1, 2))
                    noise_predict = torch.autograd.grad(Energy.sum(), noisy_action_req, create_graph=False)[0]
                    noisy_action = self.noise_scheduler.step(
                        model_output=noise_predict, timestep=k, sample=noisy_action
                    ).prev_sample

        noisy_action = noisy_action.detach().to("cpu").numpy()[0]
        action_predict = data_processing.undo_normalize_array(noisy_action, self.a_min, self.a_max)
        action_predict = action_predict[start:end, :]

        return action_predict