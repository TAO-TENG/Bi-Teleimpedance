import os.path
import torch
import torch.nn as nn
import numpy as np
from bridger.util.util import unsqueeze_xdim, indicator_function
from torch_ema import ExponentialMovingAverage
from bridger.network.conditional_unet_1D_si import InterpolantsConditionalUnet1D
from bridger.network.prior_model_network import PriorModelNetwork
from torch.nn import ModuleList
from mpl_tools import common
from dp.models import ImageEncoder, StateEncoder, iDP3Encoder
from diffusers.training_utils import EMAModel
import copy
import os.path as osp
import shutil

class StochasticInterpolants:
    def __init__(self, configs, device = None, run_id=None, ckpt_path = None):
        self.configs = configs
        self.shared_configs = common.load_omega_config("shared")
        if device is None:
            if self.configs["bridger_use_gpu"]:
                if torch.cuda.is_available():
                    try:
                        gpu_id = int(self.configs["bridger_gpu"])
                        torch.cuda.set_device(gpu_id)
                        self.device = torch.device(f"cuda:{gpu_id}")
                        common.print_info(f"Using GPU {gpu_id}")
                    except (ValueError, RuntimeError) as e:
                        common.print_error(f"Failed to set device: {e}")
                else:
                    common.print_error("Declared to use GPU but that was not available. Use CPU instead")
                    self.device = torch.device("cpu")
            else:
                common.print_warning("Chosen to use CPU")
                self.device = torch.device("cpu")
        else:
            self.device = device
        self.ckpt_path = ckpt_path
        self.interpolant_type = configs["bridger_diffuse_params"]["interpolant_type"]
        self.gamma_type = configs["bridger_diffuse_params"]["gamma_type"]
        self.epsilon_type = configs["bridger_diffuse_params"]["epsilon_type"]
        self.prior_policy = configs["prior_model_type"]
        self.action_horizon = configs["action_horizon"]

        self.d = configs["bridger_diffuse_params"]["beta_max"]
        self.obs_dim = 0
        self.t_min = 0.001
        self.gamma_inv_max = 200.0
        self.prior_model = None
        self.run_id = run_id
        if "sde_type" in configs:
            self.sde_type = configs["sde_type"]
        else:
            self.sde_type = "vs"

        if "bridger_diffuse_step" in configs:
            self.diffuse_step = configs["bridger_diffuse_step"]
            if configs["bridger_diffuse_step"] is None:
                raise ValueError("No param diffuse step has been provided.")

        self.net_module_dict = nn.ModuleDict()
        self._prepare_image_encoders()
        self._prepare_joint_position_encoders()
        self._prepare_ee_pose_encoders()
        self._prepare_ee_wrench_encoders()
        if "point_clouds_sequence" in self.configs:
            self._prepare_point_cloud_encoders()
        if self.configs["bridger_diffuse_params"]["net_type"] == "unet1D_si":
            sde_net = InterpolantsConditionalUnet1D(
                input_dim=self.configs["action_dim"],
                global_cond_dim=self.obs_dim * self.configs["obs_horizon"],
            )
            self.net_module_dict["sde_net"] = sde_net
        else:
            raise NotImplementedError
        self.ema = None
        self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)

        if self.run_id == "" or self.run_id is None:
            common.print_info("Set bridger model in 'inference' mode")
            self._is_training = False
        else:
            common.print_info("Set bridger model in 'training' mode")
            self._is_training = True

        if self._is_training:
            self.create_model_save_path()
            self._save_config()
            self.train_id = 0 if "train_id" not in self.configs else self.configs["train_id"]
            shared_configs = common.load_omega_config("shared")
            train_path = osp.join(
                osp.expanduser(shared_configs["workspace"]),
                shared_configs["train_dir_name"],
                f"{self.run_id}",
            )
            data_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["data_dir_name"])
            dataset_record_path = osp.join(
                data_path, self.shared_configs["dataset_record_file"] + f"_{self.train_id}.md"
            )
            target_record_path = osp.join(
                train_path, self.shared_configs["dataset_record_file"] + f"_{self.train_id}.md"
            )
            # dataset_record_path = osp.join(data_path, shared_configs["dataset_record_file"])
            # target_record_path = osp.join(train_path, shared_configs["dataset_record_file"])
            if osp.isfile(dataset_record_path):
                shutil.copy(dataset_record_path, target_record_path)
            else:
                common.print_warning(f"File {dataset_record_path} does not exist")
        else:
            self.net_module_dict.eval()
            self.ema_net_module_dict.eval()

    def load_prior_model(self):
        if "dp" in self.configs["prior_model_type"]:
            self.prior_model = PriorModelNetwork(self.configs, self.device)
            common.print_info("Prior model type is "+ self.configs["prior_model_type"] + ".")
        elif "vae" in self.configs["prior_model_type"]:
            from bridger.vae_model import VAEModel
            self.configs["vae_pretrain"] = True
            self.prior_model = VAEModel(self.configs, self.device)
            self.prior_model.load_model(configs=self.configs)
            common.print_info("Prior model type is vae.")
        assert self.prior_model.configs["obs_horizon"] == self.configs["obs_horizon"] and self.obs_dim == self.prior_model.obs_dim

    def epsilon(self, t):
        if self.epsilon_type == "t(t-1)":
            return t * (1 - t)
        elif self.epsilon_type == "1-t":
            return (1 - t) * 1.0
        elif self.epsilon_type == "1-sqrt(t)":
            return 1 - torch.sqrt(t)
        elif self.epsilon_type == "1-t^2":
            return 1 - torch.pow(t, 2)
        elif self.epsilon_type == "0":
            return t * 0.0
        else:
            raise NotImplementedError

    def gamma(self, t):
        if self.gamma_type == "(2t(t-1))^0.5":
            return 1.4142 * torch.sqrt(t * (1 - t))
        elif self.gamma_type == "2^0.5*t(t-1)":
            return 1.4142 * t * (1 - t)
        elif self.gamma_type == "(1-t)^2(2t)^0.5":
            return 1.4142 * torch.pow((1 - t), 2.0) * torch.sqrt(t)
        else:
            raise NotImplementedError

    def gamma_der(self, t):
        if self.gamma_type == "(2t(t-1))^0.5":
            return (1 - 2 * t) / torch.sqrt(2 * (t - torch.pow(t, 2)) + 1e-4)
        if self.gamma_type == "t(t-1)":
            return 1.4142 * (1 - 2 * t)
        elif self.gamma_type == "(1-t)^2(2t)^0.5":
            return 1.4142 * (2 * (t - 1) * torch.sqrt(t) + torch.pow((1 - t), 2.0) / (2.0 * torch.sqrt(t + 1e-4)))
        else:
            raise NotImplementedError

    def gamma_inv(self, t):
        if self.gamma_type == "(2t(t-1))^0.5":
            return torch.clamp(1 / (1.4142 * torch.sqrt(t * (1 - t) + 1e-4)), 0.0, self.gamma_inv_max)
        elif self.gamma_type == "t(t-1)":
            return torch.clamp(1 / (1.4142 * t * (1 - t) + 1e-4), 0.0, self.gamma_inv_max)
        elif self.gamma_type == "(1-t)^2(2t)^0.5":
            return torch.clamp(1 / (1.4142 * torch.pow((1 - t), 2.0) * torch.sqrt(t) + 1e-4), 0.0, self.gamma_inv_max)
        else:
            raise NotImplementedError

    def interpolant(self, x0, x1, gamma, t):
        if self.interpolant_type == "linear":
            z = self.d * torch.randn_like(x0).float().to(x0.device)

            xt = (1 - t) * x0 + t * x1 + gamma * z

        elif self.interpolant_type == "reverse_power3":
            z = self.d * torch.randn_like(x0).float().to(x0.device)
            w_x0 = 1 - torch.pow(t, 3)
            w_x1 = torch.pow(t, 3)

            xt = w_x0 * x0 + w_x1 * x1 + gamma * z
        elif self.interpolant_type == "reverse_power4":
            z = self.d * torch.randn_like(x0).float().to(x0.device)
            w_x0 = 1 - torch.pow(t, 4)
            w_x1 = torch.pow(t, 4)

            xt = w_x0 * x0 + w_x1 * x1 + gamma * z
        elif self.interpolant_type == "power3":
            z = self.d * torch.randn_like(x0).float().to(x0.device)
            w_x0 = torch.pow((1 - t), 3)
            w_x1 = 1 - torch.pow((1 - t), 3)

            xt = w_x0 * x0 + w_x1 * x1 + gamma * z
        elif self.interpolant_type == "power4":
            z = self.d * torch.randn_like(x0).float().to(x0.device)
            w_x0 = torch.pow((1 - t), 4)
            w_x1 = 1 - torch.pow((1 - t), 4)

            xt = w_x0 * x0 + w_x1 * x1 + gamma * z
        elif self.interpolant_type == "gaussian_encode_decode":
            z = self.d * torch.randn_like(x0).float().to(x0.device)
            w_x0 = torch.pow(torch.cos(t * np.pi), 2) * indicator_function(t <= 0.5)
            w_x1 = torch.pow(torch.cos(t * np.pi), 2) * indicator_function(t > 0.5)

            xt = w_x0 * x0 + w_x1 * x1 + gamma * z
        elif self.interpolant_type == "reverse_linear":
            z = self.d * torch.randn_like(x0).float().to(x0.device)
            w_x0 = (1 - 2 * t) * indicator_function(t <= 0.5)
            w_x1 = 1 - (1 - 2 * t) * indicator_function(t <= 0.5)

            xt = w_x0 * x0 + w_x1 * x1 + gamma * z
        else:
            raise NotImplementedError
        return xt, z

    def interpolant_dev(self, x1, x0, t):
        if self.interpolant_type == "linear":
            partial_t = x1 - x0
        elif self.interpolant_type == "power3":
            batch, *xdim = x1.shape
            t_reshape = unsqueeze_xdim(t, xdim)
            partial_t = 3 * torch.pow(1 - t_reshape, 2) * (x1 - x0)
        elif self.interpolant_type == "power4":
            batch, *xdim = x1.shape
            t_reshape = unsqueeze_xdim(t, xdim)
            partial_t = 4 * torch.pow(1 - t_reshape, 3) * (x1 - x0)
        elif self.interpolant_type == "reverse_power3":
            batch, *xdim = x1.shape
            t_reshape = unsqueeze_xdim(t, xdim)
            partial_t = 3 * torch.pow(t_reshape, 2) * (x1 - x0)
        elif self.interpolant_type == "reverse_power4":
            batch, *xdim = x1.shape
            t_reshape = unsqueeze_xdim(t, xdim)
            partial_t = 4 * torch.pow(t_reshape, 3) * (x1 - x0)
        elif self.interpolant_type == "gaussian_encode_decode":
            batch, *xdim = x1.shape
            t_reshape = unsqueeze_xdim(t, xdim)
            partial_t = (
                -2
                * torch.pi
                * torch.cos(torch.pi * t_reshape)
                * torch.sin(torch.pi * t_reshape)
                * indicator_function(t_reshape <= 0.5)
                * x0
            )
            partial_t += (
                -2
                * torch.pi
                * torch.cos(torch.pi * t_reshape)
                * torch.sin(torch.pi * t_reshape)
                * indicator_function(t_reshape > 0.5)
                * x1
            )
        elif self.interpolant_type == "reverse_linear":
            batch, *xdim = x1.shape
            t_reshape = unsqueeze_xdim(t, xdim)
            partial_t = -2 * indicator_function(t_reshape <= 0.5) * x0
            partial_t += 2 * indicator_function(t_reshape <= 0.5) * x1
        else:
            raise NotImplementedError

        return partial_t

    def velocity_loss(self, v_net, t, xt, x0, x1, cond):
        t = torch.clip(t, self.t_min, 1.0 - self.t_min)
        partial_t = self.interpolant_dev(x1=x1, x0=x0, t=t)
        v = v_net(xt, t, global_cond=cond)
        v_reshape = v.flatten(-2)
        partial_t_reshape = partial_t.flatten(-2)
        loss = 0.5 * torch.norm(v_reshape, dim=-1) ** 2 - torch.sum(partial_t_reshape * v_reshape, dim=-1)
        return torch.mean(loss)

    # Do the same for other loss functions
    def score_loss(self, s_net, t, x_t, z, cond):
        t = torch.clip(t, self.t_min, 1.0 - self.t_min)
        s = s_net(x_t, t, global_cond=cond)

        s_reshape = s.flatten(-2)
        z_reshape = z.flatten(-2)
        loss = 0.5 * torch.norm(s_reshape, dim=-1) ** 2 + torch.sum(z_reshape * s_reshape, dim=-1)
        return torch.mean(loss)

    def b_loss(self, b_net, t, xt, x0, x1, z, cond):
        t = torch.clip(t, self.t_min, 1.0 - self.t_min)
        partial_t = self.interpolant_dev(x1=x1, x0=x0, t=t)

        gamma_der = self.gamma_der(t)
        b = b_net(xt, t, global_cond=cond)
        b_reshape = b.flatten(-2)
        partial_t_reshape = partial_t.flatten(-2)

        batch, *xdim = b_reshape.shape
        gamma_der_reshape = unsqueeze_xdim(gamma_der, xdim)

        z_reshape = z.flatten(-2)

        loss = 0.5 * torch.norm(b_reshape, dim=-1) ** 2 - torch.sum(
            (partial_t_reshape + gamma_der_reshape * z_reshape) * b_reshape, dim=-1
        )
        return torch.mean(loss)

    def get_loss(self, batch_dict, batch_prior_dict, device):
        assert  torch.equal(batch_prior_dict["action"], batch_dict["action"])
        nobs = batch_dict["obs"].to(device).float()
        nobs_prior = batch_prior_dict["obs"].to(device).float()
        naction = batch_dict["action"].to(device).float()
        if self.prior_model is None:
            common.print_warning("No prior model has been provided, using random actions as prior")
            prior_action = torch.randn(naction.shape).float().to(naction.device)
        else:
            with torch.no_grad():
                if "vae" in self.prior_policy:
                    prior_action = self.prior_model.sample(cond=nobs_prior)
                elif "dp" in self.prior_policy:
                    prior_action = self.prior_model.sample(obs_cond=nobs_prior, batch_size=batch_prior_dict["obs"].shape[0])
                else:
                    raise ValueError("Prior_policy missed!")
                prior_action = prior_action.float().to(device)

        obs_cond = nobs
        target = naction
        source = prior_action
        # ===== compute loss =====
        step = torch.rand(target.shape[0]).to(device)
        xt, noise = self.q_sample(step, source, target)
        v_loss = self.velocity_loss(v_net=self.net_module_dict["sde_net"].v_net, t=step, xt=xt, x0=source, x1=target, cond=obs_cond)
        s_loss = self.score_loss(s_net=self.net_module_dict["sde_net"].s_net, t=step, x_t=xt, z=noise, cond=obs_cond)
        # b_loss = self.b_loss(b_net=self.net.b_net, t=step, xt=xt, x0=source, x1=target, z=noise, cond=obs_cond)
        loss = v_loss + s_loss
        loss_info = {"v_loss": v_loss, "s_loss": s_loss}
        # loss = v_loss + s_loss + b_loss
        # loss_info = {"v_loss": v_loss, "s_loss": s_loss, "b_loss": b_loss}
        return loss, loss_info

    def log_info(self, writer, log, loss_info, optimizer, itr, num_itr):
        writer.add_scalar(itr, "v_loss", loss_info["v_loss"].detach())
        writer.add_scalar(itr, "s_loss", loss_info["s_loss"].detach())
        # writer.add_scalar(itr, "b_loss", loss_info["b_loss"].detach())

        # log.info(
        #     "train_it {}/{} | lr:{} | b_loss:{} | v_loss:{} | s_loss:{}".format(
        #         1 + itr,
        #         num_itr,
        #         "{:.2e}".format(optimizer.param_groups[0]["lr"]),
        #         "{:+.5f}".format(loss_info["b_loss"].item()),
        #         "{:+.5f}".format(loss_info["v_loss"].item()),
        #         "{:+.5f}".format(loss_info["s_loss"].item()),
        #     )
        # )

        log.info(
            "train_it {}/{} | lr:{} | v_loss:{} | s_loss:{}".format(
                1 + itr,
                num_itr,
                "{:.2e}".format(optimizer.param_groups[0]["lr"]),
                "{:+.5f}".format(loss_info["v_loss"].item()),
                "{:+.5f}".format(loss_info["s_loss"].item()),
            )
        )

    def q_sample(self, t, x0, x1):
        """Sample q(x_t | x_0, x_1), i.e. eq 11"""
        batch, *xdim = x0.shape
        t_batch = unsqueeze_xdim(t, xdim)
        t_batch = torch.clip(t_batch, self.t_min, 1.0 - self.t_min)

        gamma = self.gamma(t_batch)
        xt, z = self.interpolant(x0=x0, x1=x1, gamma=gamma, t=t_batch)

        return xt.detach(), z

    def sample(self, x_prior, cond, diffuse_step=10, recod_traj=False):
        """

        :param x_prior: (batch, feature)
        :param sde_type: vs, bs
        :param save_path:
        :return:
        """
        if self.sde_type == "vs":
            x_target, x_target_traj = self.sde_vs(
                v_net=self.net_module_dict["sde_net"].v_net,
                s_net=self.net_module_dict["sde_net"].s_net,
                x_initial=x_prior,
                cond=cond,
                delta_t=float(1.0 / diffuse_step),
                score_weight=1.0,
                direction="forward",
            )
        elif self.sde_type == "bs":
            x_target, x_target_traj = self.sde_bs(
                b_net=self.net_module_dict["sde_net"].b_net,
                s_net=self.net_module_dict["sde_net"].s_net,
                x_initial=x_prior,
                cond=cond,
                delta_t=float(1.0 / diffuse_step),
                score_weight=1.0,
                direction="forward",
            )
        else:
            raise NotImplementedError
        if recod_traj:
            return x_target, x_target_traj
        else:
            return x_target

    def sde_bs(self, b_net, s_net, x_initial, cond, delta_t=0.025, score_weight=1.0, direction="forward"):
        # Number of steps and samples
        n_steps = int(1.0 / delta_t)
        n_samples = x_initial.shape[0]

        # Create a tensor to hold the samples at each time step
        x_values = [[]] * (n_steps + 1)
        x_values[0] = x_initial

        # Simulate the SDE
        for t in range(1, n_steps + 1):
            current_x = x_values[t - 1]

            # Create a tensor of shape (n_samples, 1) filled with the current time value
            t_tensor = torch.full((n_samples,), t / n_steps).float().to(x_initial.device)
            t_tensor = torch.clip(t_tensor, self.t_min, 1.0 - self.t_min)

            if direction == "forward":
                b_value = b_net(current_x, t_tensor, global_cond=cond).detach()
                s_value = s_net(current_x, t_tensor, global_cond=cond).detach()
                gamma_inv = self.gamma_inv(t_tensor)
            elif direction == "backward":
                b_value = b_net(current_x, 1.0 - t_tensor, global_cond=cond).detach()

                s_value = s_net(current_x, 1.0 - t_tensor, global_cond=cond).detach()
                gamma_inv = self.gamma_inv(1.0 - t_tensor)
            else:
                raise NotImplementedError

            batch, *xdim = s_value.shape
            gamma_inv = unsqueeze_xdim(gamma_inv, xdim)
            s_value = s_value * gamma_inv

            # Generate the Wiener process increment
            dW = self.d * torch.randn_like(current_x).float().to(x_initial.device)

            if direction == "forward":
                noise_scale = delta_t * torch.sqrt(2 * self.epsilon(t_tensor[0]))
                score_epsilon = score_weight * self.epsilon(t_tensor[0])
                new_x = current_x + (b_value + score_epsilon * s_value) * delta_t

                # print(noise_scale, t_tensor[0], self.epsilon(t_tensor[0]))
            elif direction == "backward":
                noise_scale = delta_t * torch.sqrt(2 * self.epsilon(1.0 - t_tensor[0]))
                score_epsilon = score_weight * self.epsilon(1.0 - t_tensor[0])
                new_x = current_x - (b_value - score_epsilon * s_value) * delta_t
            else:
                raise NotImplementedError
            new_x += noise_scale * dW
            x_values[t] = new_x

        return x_values[-1], x_values

    def sde_vs(self, v_net, s_net, x_initial, cond, delta_t=0.025, score_weight=1.0, direction="forward"):
        n_steps = int(1.0 / delta_t)
        n_samples = x_initial.shape[0]

        # Create a tensor to hold the samples at each time step
        x_values = [[]] * (n_steps + 1)
        x_values[0] = x_initial

        # Simulate the SDE
        for t in range(1, n_steps + 1):
            current_x = x_values[t - 1]

            # Create a tensor of shape (n_samples, 1) filled with the current time value
            t_tensor = torch.full((n_samples,), t / n_steps).float().to(x_initial.device)
            t_tensor = torch.clip(t_tensor, self.t_min, 1.0 - self.t_min)

            if direction == "forward":
                gamma_t, dot_gamma_t = self.gamma(t_tensor), self.gamma_der(t_tensor)
                v_value = v_net(current_x, t_tensor, global_cond=cond).detach()
                s_value = s_net(current_x, t_tensor, global_cond=cond).detach()
                gamma_inv = self.gamma_inv(t_tensor)
            elif direction == "backward":
                gamma_t, dot_gamma_t = self.gamma(1.0 - t_tensor), self.gamma_der(1.0 - t_tensor)
                v_value = v_net(current_x, 1.0 - t_tensor, global_cond=cond).detach()
                s_value = s_net(current_x, 1.0 - t_tensor, global_cond=cond).detach()
                gamma_inv = self.gamma_inv(1.0 - t_tensor)
            else:
                raise NotImplementedError

            batch, *xdim = s_value.shape
            gamma_inv = unsqueeze_xdim(gamma_inv, xdim)
            s_value = s_value * gamma_inv

            dot_gamma_gamma_t = dot_gamma_t.float().to(x_initial.device) * gamma_t.float().to(x_initial.device)
            dot_gamma_gamma_t = unsqueeze_xdim(dot_gamma_gamma_t, xdim)
            b_value = v_value - dot_gamma_gamma_t * s_value * self.epsilon(t_tensor[0])

            # Generate the Wiener process increment
            dW = self.d * torch.randn_like(current_x).float().to(x_initial.device)

            if direction == "forward":
                noise_scale = delta_t * torch.sqrt(2 * self.epsilon(t_tensor[0]))
                score_epsilon = score_weight * self.epsilon(t_tensor[0])
                new_x = current_x + (b_value + score_epsilon * s_value) * delta_t
            elif direction == "backward":
                noise_scale = delta_t * torch.sqrt(2 * self.epsilon(1.0 - t_tensor[0]))
                score_epsilon = score_weight * self.epsilon(1.0 - t_tensor[0])
                new_x = current_x - (b_value - score_epsilon * s_value) * delta_t
            else:
                raise NotImplementedError
            new_x += noise_scale * dW
            x_values[t] = new_x

        return x_values[-1], x_values

    def load_model(self, prior_id = None):
        if self.configs["bridger_pretrain"]:
            checkpoint = torch.load(os.path.expanduser(os.path.join(self.configs["bridger_save_dir"], "bridger_model.pt")), map_location="cpu")
            self.net_module_dict.load_state_dict(checkpoint["net"])
            self.ema_net_module_dict.load_state_dict(checkpoint["ema"])
        else:
            if not self.configs["use_bridger_encoders"]:
                self.load_encoders(prior_id, self.configs["freeze_encoders"])

        if self.configs["freeze_encoders"]:
            self.ema = EMAModel(parameters=self.net_module_dict["sde_net"].parameters(), power=0.75)
        else:
            self.ema = EMAModel(parameters=self.net_module_dict.parameters(), power=0.75)

        self.net_module_dict.to(self.device)
        self.ema_net_module_dict.to(self.device)
        self.ema.to(self.device)

    def save_model(self, ckpt_path, itr):
        ckpt_path = osp.expanduser(ckpt_path)
        self.to_ema()
        torch.save(
            {
                "net": self.net_module_dict.state_dict(),
                "ema": self.ema_net_module_dict.state_dict(),
            },
            os.path.join(ckpt_path, "bridger_model.pt"),
        )

        torch.save(
            {
                "net": self.net_module_dict.state_dict(),
                "ema": self.ema_net_module_dict.state_dict(),
            },
            os.path.join(ckpt_path, f"bridger_model_{itr}.pt"),
        )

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

    def predict(self, obs_deque):
        self.prior_model.ema_net_module_dict.eval()
        with torch.no_grad():
            features = []
            prior_features = []

            joint_position_samples = self._get_sample(obs_deque, "joint_positions")
            q_features = self.net_module_dict["q_encoder"](joint_position_samples.flatten(end_dim=1))
            q_features = q_features.reshape(*joint_position_samples.shape[:2], -1)
            features.append(q_features)
            prior_q_features = self.prior_model.net_module_dict["q_encoder"](joint_position_samples.flatten(end_dim=1))
            prior_q_features = prior_q_features.reshape(*joint_position_samples.shape[:2], -1)
            prior_features.append(prior_q_features)

            ee_pose_samples = self._get_sample(obs_deque, "ee_poses")
            x_features = self.net_module_dict["x_encoder"](ee_pose_samples.flatten(end_dim=1))
            x_features = x_features.reshape(*ee_pose_samples.shape[:2], -1)
            features.append(x_features)
            prior_x_features = self.prior_model.net_module_dict["x_encoder"](ee_pose_samples.flatten(end_dim=1))
            prior_x_features = prior_x_features.reshape(*ee_pose_samples.shape[:2], -1)
            prior_features.append(prior_x_features)

            ee_wrench_samples = self._get_sample(obs_deque, "ee_wrenches")
            w_features = self.net_module_dict["w_encoder"](ee_wrench_samples.flatten(end_dim=1))
            w_features = w_features.reshape(*ee_wrench_samples.shape[:2], -1)
            features.append(w_features)
            prior_w_features = self.prior_model.net_module_dict["w_encoder"](ee_wrench_samples.flatten(end_dim=1))
            prior_w_features = prior_w_features.reshape(*ee_wrench_samples.shape[:2], -1)
            prior_features.append(prior_w_features)

            image_samples = self._get_sample(obs_deque, "images")
            images = [image_samples[:, :, i] for i in range(image_samples.shape[2])]  # [1, obs_horizon, M, C, H, W]
            image_features = [
                self.net_module_dict["image_encoder"][i](image.flatten(end_dim=1))
                for i, image in enumerate(images)
            ]
            image_features = torch.stack(image_features, dim=2)
            image_features = image_features.reshape(*image_samples.shape[:2], -1)
            features.append(image_features)
            prior_image_features = [
                self.prior_model.net_module_dict["image_encoder"][i](image.flatten(end_dim=1))
                for i, image in enumerate(images)
            ]
            prior_image_features = torch.stack(prior_image_features, dim=2)
            prior_image_features = prior_image_features.reshape(*image_samples.shape[:2], -1)
            prior_features.append(prior_image_features)

            if "point_clouds_sequence" in self.configs:
                point_cloud_samples = self._get_sample(obs_deque, "point_clouds")
                point_clouds = [
                    point_cloud_samples[:, :, i] for i in range(point_cloud_samples.shape[2])
                ]  # [1, obs_horizon, M, N, C]
                pc_features = [
                    self.net_module_dict["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1))
                    for i, point_cloud in enumerate(point_clouds)
                ]
                pc_features = torch.stack(pc_features, dim=2)
                pc_features = pc_features.reshape(*point_cloud_samples.shape[:2], -1)
                features.append(pc_features)
                prior_pc_features = [
                    self.prior_model.net_module_dict["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1))
                    for i, point_cloud in enumerate(point_clouds)
                ]
                prior_pc_features = torch.stack(prior_pc_features, dim=2)
                prior_pc_features = prior_pc_features.reshape(*point_cloud_samples.shape[:2], -1)
                prior_features.append(prior_pc_features)

            obs_features = torch.cat(features, dim=-1)
            obs_cond = obs_features.flatten(start_dim=1)  # tensor(1, obs_dim*obs_horizon)
            prior_obs_features = torch.cat(prior_features, dim=-1)
            prior_obs_cond = prior_obs_features.flatten(start_dim=1)  # tensor(1, obs_dim*obs_horizon)

            if self.prior_model is None:
                common.print_warning("No prior model has been provided, using random actions as prior")
                raise ValueError("Prior model missed!")
            else:
                if self.prior_policy == "vae":
                    prior_action = self.prior_model.sample(cond=prior_obs_cond)
                elif self.prior_policy == "heuristic":
                    # TODO add heuristic policy
                    raise NotImplementedError("The heuristic policy is not implemented yet")
                elif "dp" in self.prior_policy:
                    prior_action = self.prior_model.sample(obs_cond=prior_obs_cond, batch_size=prior_obs_cond.shape[0])
                else:
                    raise ValueError("Prior_policy missed!")
            prior_action = prior_action.float().to(self.device)
            model_actions = self.sample(x_prior=prior_action, cond=obs_cond, diffuse_step=self.diffuse_step)
            naction = model_actions.detach().cpu().numpy()
            naction = naction[0]
            action_pred = naction
        return action_pred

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

    def load_encoders(self, prior_id, freeze_encoders=False):
        shared_configs = common.load_omega_config("shared")
        train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
        train_folders = os.listdir(train_ws)
        if prior_id not in train_folders:
            common.print_warning(
                f"Given prior model folder '{prior_id}' is not in known train folders:\n {train_folders}")
            exit(-1)
        if self.configs["prior_model_type"]=="vae":
            path = osp.join(train_ws, prior_id, shared_configs["ckpt_dir_name"],"vae_model.pt")
        elif self.configs["prior_model_type"]=="dp":
            path = osp.join(train_ws, prior_id, shared_configs["ckpt_dir_name"], "last.ckpt")
        else:
            raise NotImplementedError("Prior model type "+ self.configs["prior_model_type"] +" not implemented")

        if not os.path.exists(path):
            raise FileNotFoundError
        basename = os.path.basename(path)
        dir_name = os.path.dirname(path)
        state_dict = torch.load(path, map_location=self.device)
        key_list = ["image_encoder", "q_encoder", "x_encoder", "w_encoder"]
        key_list_ema = ["ema_image_encoder", "ema_q_encoder", "ema_x_encoder", "ema_w_encoder"]
        for key, value in state_dict.items():
            if key in key_list:
                self.net_module_dict[key].load_state_dict(value)
                if freeze_encoders:
                    self.net_module_dict[key].eval()
            if "point_clouds_sequence" in self.configs and key=="point_cloud_encoder":
                self.net_module_dict[key].load_state_dict(value)
                if freeze_encoders:
                    self.net_module_dict[key].eval()

        if os.path.exists(os.path.join(dir_name, "ema_" + basename)):
            ema_state_dict = torch.load(os.path.join(dir_name, "ema_" + basename), map_location=self.device)
            for key, value in ema_state_dict.items():
                if key in key_list_ema:
                    key = key.split("ema_")[1]
                    self.ema_net_module_dict[key].load_state_dict(value)
                    if freeze_encoders:
                        self.ema_net_module_dict[key].eval()
                if "point_clouds_sequence" in self.configs and key == "ema_point_cloud_encoder":
                    key = key.split("ema_")[1]
                    self.ema_net_module_dict[key].load_state_dict(value)
                    if freeze_encoders:
                        self.ema_net_module_dict[key].eval()
        else:
            self.ema_net_module_dict = copy.deepcopy(self.net_module_dict)

    def to_ema(self):
        # Weights of the EMA model is used for inference
        if self.configs["freeze_encoders"]:
            self.ema.copy_to(self.ema_net_module_dict["sde_net"].parameters())
        else:
            self.ema.copy_to(self.ema_net_module_dict.parameters())

    def create_model_save_path(self):
        shared_configs = common.load_omega_config("shared")
        train_path = osp.join(
            shared_configs["workspace"],
            shared_configs["train_dir_name"],
            f"{self.run_id}",
        )
        self.model_save_path = osp.join(train_path, shared_configs["ckpt_dir_name"])
        self.configs["bridger_save_dir"] = self.model_save_path
        if not os.path.exists(os.path.expanduser(self.model_save_path)):
            os.makedirs(os.path.expanduser(self.model_save_path), exist_ok=False)
        common.print_info(f"Trained vae models will be save to {os.path.expanduser(self.model_save_path)}")

    def _save_config(self):
        save_path = os.path.join(os.path.expanduser(self.model_save_path), f"{self.run_id}.yaml")
        common.save_omega_config(self.configs, save_path)