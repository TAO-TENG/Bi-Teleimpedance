import torch
import torch.nn as nn
from torch.nn import ModuleList
from bridger.network.conditional_mlp_1D_vae import SimpleMLP, NormalMLP, VAEConditionalMLP
import os
import shutil
import os.path as osp
import copy
from dp.models import ImageEncoder, StateEncoder, iDP3Encoder
from diffusers.training_utils import EMAModel
from mpl_tools import common

def kl_divergence_normal(mean1, mean2, std1, std2):
    # mean1, std1: post dist
    # mean2 std2: prior dist
    kl_loss = ((std2 + 1e-9).log() - (std1 + 1e-9).log()
               + (std1.pow(2) + (mean2 - mean1).pow(2))
               / (2 * std2.pow(2) + 1e-9) - 0.5).sum(-1).mean()
    return kl_loss


class VAEModel:
    def __init__(self, configs, device, run_id=None):
        self.configs = configs
        self.device = device
        self.obs_dim = 0
        self.net_module_dict = nn.ModuleDict()
        self._prepare_image_encoders()
        self._prepare_joint_position_encoders()
        self._prepare_ee_pose_encoders()
        self._prepare_ee_wrench_encoders()
        if "point_clouds_sequence" in self.configs:
            self._prepare_point_cloud_encoders()
        self._prepare_vae_net()

        self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)
        self.ema = EMAModel(parameters=self.net_module_dict.parameters(), power=0.75)
        self.to_device()
        self.anneal_factor = 0.0
        self.prior_policy = 'gaussian'
        self.configs["obs_dim"] = self.obs_dim

        self.run_id = run_id
        if self.run_id == "" or self.run_id is None:
            common.print_info("Set vae model in 'inference' mode")
            self._is_training = False
        else:
            common.print_info("Set vae model in 'training' mode")
            self._is_training = True

        if self._is_training:
            self.create_model_save_path()
            self._save_config(configs["model_class"])
            shared_configs = common.load_omega_config("shared")
            train_path = osp.join(
                osp.expanduser(shared_configs["workspace"]),
                shared_configs["train_dir_name"],
                f"{self.run_id}",
            )
            data_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["data_dir_name"])
            dataset_record_path = osp.join(data_path, shared_configs["dataset_record_file"])
            target_record_path = osp.join(train_path, shared_configs["dataset_record_file"])
            if osp.isfile(dataset_record_path):
                shutil.copy(dataset_record_path, target_record_path)

    def sample(self, cond=None, x_prior=None, diffuse_step=None):
        num_sample = cond.shape[0]
        latent_sample = torch.randn((num_sample, self.net_module_dict["vae_net"].latent_dim)).to(cond.device)
        action_hat = self.net_module_dict["vae_net"].decoder(torch.cat([cond, latent_sample], dim=-1))
        action_hat = action_hat.reshape(-1, self.net_module_dict["vae_net"].pred_horizon, self.net_module_dict["vae_net"].action_dim)
        return action_hat

    def get_loss(self, batch_dict, device):
        nobs = batch_dict['obs'].to(device).float().flatten(start_dim=1)
        naction = batch_dict['action'].to(device).float()

        # sample noise to add to actions
        latent_post_dist = self.net_module_dict["vae_net"].encoder(torch.cat([nobs, naction.flatten(1)], dim=-1))
        latent_post_rsample = latent_post_dist.rsample()
        latent_post_mean = latent_post_dist.mean
        latent_post_std = latent_post_dist.stddev

        latent_prior_mean = torch.zeros_like(latent_post_mean).float().to(device)
        latent_prior_std = torch.ones_like(latent_post_std).float().to(device)

        # predict the noise residual
        # reconstruction loss
        action_rec = self.net_module_dict["vae_net"].decoder(torch.cat([nobs, latent_post_rsample], dim=-1))
        rec_loss = torch.nn.functional.mse_loss(action_rec, naction.flatten(1)) * 10.0
        kl_loss = self.anneal_factor * kl_divergence_normal(latent_post_mean, latent_prior_mean, latent_post_std, latent_prior_std)

        self.anneal_factor += 0.0001
        self.anneal_factor = 0.1 if self.anneal_factor > 0.1 else self.anneal_factor

        loss = rec_loss + kl_loss
        loss_info = {'loss': loss}
        return loss, loss_info

    def log_info(self, writer, log, loss_info, optimizer, itr, num_itr):
        writer.add_scalar(itr, 'loss', loss_info['loss'].detach())

        log.info("train_it {}/{} | lr:{} | loss:{}".format(
            1 + itr,
            num_itr,
            "{:.2e}".format(optimizer.param_groups[0]['lr']),
            "{:+.2f}".format(loss_info['loss'].item()),
        ))

    def load_model(self, configs):
        if self.configs["vae_pretrain"]:
            shared_configs = common.load_omega_config("shared")
            train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
            train_folders = os.listdir(train_ws)
            prior_id = self.configs["prior_id"]
            if prior_id not in train_folders:
                common.print_warning(
                    f"Given prior model folder '{prior_id}' is not in known train folders:\n {train_folders}")
                exit(-1)
            path = osp.join(train_ws, prior_id, shared_configs["ckpt_dir_name"], "vae_model.pt")
            if not os.path.exists(path):
                raise FileNotFoundError

            basename = os.path.basename(path)
            dir_name = os.path.dirname(path)
            state_dict = torch.load(path, map_location=self.device)

            # self.net_module_dict.load_state_dict(state_dict)
            self.net_module_dict["image_encoder"].load_state_dict(state_dict["image_encoder"])
            self.net_module_dict["q_encoder"].load_state_dict(state_dict["q_encoder"])
            self.net_module_dict["x_encoder"].load_state_dict(state_dict["x_encoder"])
            self.net_module_dict["w_encoder"].load_state_dict(state_dict["w_encoder"])
            self.net_module_dict["vae_net"].load_state_dict(state_dict["vae_net"])
            if "point_clouds_sequence" in self.configs:
                self.net_module_dict["point_cloud_encoder"].load_state_dict(state_dict["point_cloud_encoder"])
            self.net_module_dict.eval()
            if os.path.exists(os.path.join(dir_name, "ema_" + basename)):
                ema_state_dict = torch.load(os.path.join(dir_name, "ema_" + basename), map_location=self.device)
                # ema_state_dict = {rename_key(k): v for k, v in ema_state_dict.items()}
                # self.ema_net_module_dict.load_state_dict(ema_state_dict)
                self.ema_net_module_dict["image_encoder"].load_state_dict(ema_state_dict["ema_image_encoder"])
                self.ema_net_module_dict["q_encoder"].load_state_dict(ema_state_dict["ema_q_encoder"])
                self.ema_net_module_dict["x_encoder"].load_state_dict(ema_state_dict["ema_x_encoder"])
                self.ema_net_module_dict["w_encoder"].load_state_dict(ema_state_dict["ema_w_encoder"])
                self.ema_net_module_dict["vae_net"].load_state_dict(ema_state_dict["ema_vae_net"])
                if "point_clouds_sequence" in self.configs:
                    self.ema_net_module_dict["point_cloud_encoder"].load_state_dict(ema_state_dict["ema_point_cloud_encoder"])
            else:
                # self.ema_net_module_dict.load_state_dict(state_dict)
                self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)
            self.ema_net_module_dict.eval()
        self.to_device()
        #
        # self.ema = ExponentialMovingAverage(self.net.parameters(), decay=0.75)
        # if configs['pretrain']:
        #     checkpoint = torch.load(os.path.join(configs['pt_path'], "model.pt"), map_location="cpu")
        #     self.net.load_state_dict(checkpoint['net'])
        #     self.ema.load_state_dict(checkpoint["ema"])
        #
        # self.net.to(device)
        # self.ema.to(device)

    def save_model(self, ckpt_path, itr):
        dir_name = ckpt_path
        basename = "vae_model.pt"
        if not os.path.exists(dir_name):
            os.makedirs(dir_name)
        self.to_ema()
        torch.save({
            "ema_image_encoder": self.ema_net_module_dict["image_encoder"].state_dict(),
            "ema_q_encoder": self.ema_net_module_dict["q_encoder"].state_dict(),
            "ema_x_encoder": self.ema_net_module_dict["x_encoder"].state_dict(),
            "ema_w_encoder": self.ema_net_module_dict["w_encoder"].state_dict(),
            "ema_point_cloud_encoder": self.ema_net_module_dict["point_cloud_encoder"].state_dict() if "point_clouds_sequence" in self.configs else None,
            "ema_vae_net": self.ema_net_module_dict["vae_net"].state_dict(),
        },
            os.path.join(dir_name, "ema_" + basename))

        torch.save({
            "image_encoder": self.net_module_dict["image_encoder"].state_dict(),
            "q_encoder": self.net_module_dict["q_encoder"].state_dict(),
            "x_encoder": self.net_module_dict["x_encoder"].state_dict(),
            "w_encoder": self.net_module_dict["w_encoder"].state_dict(),
            "point_cloud_encoder": self.net_module_dict["point_cloud_encoder"].state_dict() if "point_clouds_sequence" in self.configs else None,
            "vae_net": self.net_module_dict["vae_net"].state_dict(),
            },
            os.path.join(dir_name, basename))

        basename = "vae_model_" + str(itr) + ".pt"
        torch.save({
            "ema_image_encoder": self.ema_net_module_dict["image_encoder"].state_dict(),
            "ema_q_encoder": self.ema_net_module_dict["q_encoder"].state_dict(),
            "ema_x_encoder": self.ema_net_module_dict["x_encoder"].state_dict(),
            "ema_w_encoder": self.ema_net_module_dict["w_encoder"].state_dict(),
            "ema_point_cloud_encoder": self.ema_net_module_dict["point_cloud_encoder"].state_dict() if "point_clouds_sequence" in self.configs else None,
            "ema_vae_net": self.ema_net_module_dict["vae_net"].state_dict(),
        },
            os.path.join(dir_name, "ema_" + basename))

        torch.save({
            "image_encoder": self.net_module_dict["image_encoder"].state_dict(),
            "q_encoder": self.net_module_dict["q_encoder"].state_dict(),
            "x_encoder": self.net_module_dict["x_encoder"].state_dict(),
            "w_encoder": self.net_module_dict["w_encoder"].state_dict(),
            "point_cloud_encoder": self.net_module_dict["point_cloud_encoder"].state_dict() if "point_clouds_sequence" in self.configs else None,
            "vae_net": self.net_module_dict["vae_net"].state_dict(),
        },
            os.path.join(dir_name, basename))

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

    def _prepare_vae_net(self):
        if self.configs["vae_net_params"]['net_type'] == 'vae_mlp':
            self.net_module_dict["vae_net"] = VAEConditionalMLP(
                action_dim=self.configs['action_dim'],
                pred_horizon=self.configs['action_horizon'],
                global_cond_dim=self.obs_dim * self.configs['obs_horizon'],
                latent_dim=self.configs["vae_net_params"]['latent_dim'],
                layer=self.configs["vae_net_params"]['layer']
            )
        else:
            raise NotImplementedError

    def to_ema(self):
        # Weights of the EMA model is used for inference
        self.ema.copy_to(self.ema_net_module_dict.parameters())

    def to_device(self):
        self.net_module_dict.to(self.device)
        self.ema.to(self.device)
        self.ema_net_module_dict.to(self.device)

    def create_model_save_path(self):
        shared_configs = common.load_omega_config("shared")
        train_path = osp.join(
            osp.expanduser(shared_configs["workspace"]),
            shared_configs["train_dir_name"],
            f"{self.run_id}",
        )
        self.model_save_path = osp.join(train_path, shared_configs["ckpt_dir_name"])
        self.configs["vae_save_dir"] = self.model_save_path
        if not os.path.exists(os.path.expanduser(self.model_save_path)):
            os.makedirs(os.path.expanduser(self.model_save_path), exist_ok=False)
        common.print_info(f"Trained vae models will be save to {os.path.expanduser(self.model_save_path)}")

    def _save_config(self, model_class):
        save_path = os.path.join(os.path.expanduser(self.model_save_path), f"{model_class}_{self.run_id}.yaml")
        common.save_omega_config(self.configs, save_path)