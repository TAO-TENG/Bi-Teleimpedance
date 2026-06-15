import faiss
import numpy as np
import torch
from typing import Dict, Any
from dp.policy_interface import PolicyInterface
from utils.utils_stats import ecdf_quantile, l2_normalize
from typing import Union
import os
import glob
import os.path as osp
from dp.policy_agent import DiffusionPolicyAgent
from mpl_tools import common
import collections
import json
import statistics
import copy
ArrayLike = Union[np.ndarray, torch.Tensor]

class ModelInterface:
    def __init__(self, model_id, epoch):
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

        if epoch == -1:
            ckpt_path = osp.join(ckpt_dir, "last.ckpt")
        else:
            ckpt_path = osp.join(ckpt_dir, f"model_epoch_{epoch}.ckpt")
        assert (osp.isfile(ckpt_path)), common.print_error("The epoch version of model doesn't exist.")

        config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))

        assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
        config_path = config_path[0]
        common.print_info(f"Using config from file {config_path}")
        self.config_path = config_path

        config_name = osp.basename(config_path)
        if "left" in config_name:
            self.arm_id = "left"
        elif "right" in config_name:
            self.arm_id = "right"
        elif "dual" in config_name:
            self.arm_id = "dual"
        else:
            common.print_error(f"Config_name doesn't have a prefix included in left/right/dual.")
            return

        if not osp.exists(ckpt_path):
            raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")

        self.dp_agent = DiffusionPolicyAgent(config_path, ckpt_path)
        common.print_info(f"Created agent for {model_id} | {dataset_name}")

        self.task_completeness_threshold = 0.99

    def get_action(self, observation):
        # CAUTION dzp Assume all model share the same data format
        # obs = self.dp_agent.policy_interface.get_one_observation_from_frame(observation)
        action, task_completeness = self.dp_agent.get_action(observation)

        if task_completeness > self.task_completeness_threshold:
            all_complete = True
            return None, all_complete

        return action, False

    def get_config_path(self):
        return self.config_path

    def get_arm_id(self):
        return self.arm_id

class KNNConfidence:
    def __init__(
        self,
        config: dict,
        epoch,
        store_dir,
        policy_interface: PolicyInterface,
        K: int = 512,
        Ns: int = 1,
        use_weighted_knn: bool = False,
    ):
        """
        Conf = q^alpha * (1 - u)^beta * r_phys^delta
        其中：
          q = 1 - ECDF_EN(E_med)     # EN来自K近邻能量
          u = normalized variability # 能量或样本的稳定性
          r_phys = exp(-cost_phys/tau) 或 [0,1]
        """
        assert config["predict_mode"] == "classic"
        assert config["action_type"] in ["joint", "ee_pose", "joint_wrench", "ee_pose_wrench"]
        assert config["train_energy"]
        self.suffix = config["action_type"]
        self.configs = config
        self.store_dir = store_dir
        self.policy_interface = policy_interface
        self.ema_net_module_dict = copy.deepcopy(policy_interface.network.ema_net_module_dict)
        self.device = policy_interface.device
        self.K = K
        self.Ns = Ns
        self.use_weighted_knn = use_weighted_knn
        # 加载索引数据集能量、condition相关参数
        if epoch == -1:
            suffix = "last"
        else:
            suffix = str(epoch)
        self.index = faiss.read_index(os.path.join(store_dir, f"knn_{suffix}.index"))
        self.E_train = np.load(os.path.join(store_dir, f"energy_{suffix}.npy")).astype('float32') # [n*B]
        self.cond_stats = np.load(os.path.join(store_dir, f"cond_stats_{suffix}.npz"))
        self.cond_mean , self.cond_std = self.cond_stats["mean"], self.cond_stats["std"] # [cond_dim]
        self.cond_norm_train = np.load(os.path.join(store_dir, f"cond_norm_{suffix}.npy")).astype('float32') # []
        self.serializable_result_list = []
        self.global_q = []
        self.global_e_median = []
        self.test_global_result = {}

    @torch.no_grad()
    def infer(
        self,
        obs_deque,
        seeds: list = None
    ) -> Dict[str, Any]:
        # encoding
        obs_cond = self.policy_interface.network.encode_features(obs_deque) # [1, cond_dim]
        # normalization
        cond_norm_stack = l2_normalize(obs_cond, self.cond_mean, self.cond_std)

        idxs, sims = self._knn(cond_norm_stack)  # numpy arrays

        # 取近邻的E与Z
        ind_b = idxs[0]  # [K]
        eN = torch.from_numpy(self.E_train[ind_b]).to(self.device)  # [K]
        condN = torch.from_numpy(self.cond_norm_train[ind_b]).to(self.device)  # [K, d]

        # Sample and calculate the energy
        # The shape of the sampled x0_sample is [B, S, cond_dim]
        if seeds is None:
            seeds = list(range(self.Ns))
        x0_samples = []
        for s in seeds:
            torch.manual_seed(s)
            predict_horizon = self.configs["predict_horizon"]
            noisy_action = torch.randn(
                (1, predict_horizon, self.configs["action_dim_" + self.suffix]), device=self.device
            )
            if self.configs["use_ddim"]:
                self.policy_interface.network.noise_scheduler.set_timesteps(self.configs["num_inference_iters"])
            else:
                self.policy_interface.network.noise_scheduler.set_timesteps(self.configs["num_diffusion_iters"])
            for k in self.policy_interface.network.noise_scheduler.timesteps:
                # EBM-diffusion
                with torch.enable_grad():
                    noisy_action_req = noisy_action.detach().requires_grad_(True)
                    f = self.ema_net_module_dict["noise_prediction_net"](
                        sample=noisy_action_req, timestep=k, global_cond=obs_cond)
                    Energy = 0.5 * (f ** 2).sum(dim=(1, 2))
                    noise_predict = torch.autograd.grad(Energy.sum(), noisy_action_req, create_graph=False)[0]
                noisy_action = self.policy_interface.network.noise_scheduler.step(
                    model_output=noise_predict, timestep=k, sample=noisy_action
                ).prev_sample
            x0_samples.append(noisy_action)
        x0_stack = torch.stack(x0_samples, dim=1)  # [1, S, x_dim]

        # 对每个样本计算能量
        E_s_list = []
        with torch.no_grad():
            for s in range(x0_stack.size(1)):
                    batch_size = 1
                    time_array = torch.full((batch_size,), 0.0, dtype=torch.float32, device=self.device)
                    noise_prediction_net = self.ema_net_module_dict["noise_prediction_net"](x0_stack[:, s, :], time_array, global_cond=obs_cond)
                    energy = 0.5 * (noise_prediction_net ** 2).sum(dim=(1, 2)) # [B,]
                    assert energy.size(0) == batch_size and energy.dim() == 1
                    energy = energy.detach().to("cpu").numpy().astype('float32')
                    E_s_list.append(energy)
        E_s_list = [torch.tensor(e) if isinstance(e, np.ndarray) else e for e in E_s_list]
        E_s = torch.stack(E_s_list, dim=1)  # [1, S]
        E_med = E_s.median(dim=1).values  # [1]

        e_neighbors = eN  # [K]
        cond_neighbors = condN  # [K, cond_dim]
        # 分位数 p = ECDF(e_neighbors)(E_med_b)
        p_b = self._weighted_cdf(e_neighbors, E_med[0], cond_norm_stack[0], cond_neighbors)
        q_b = 1.0 - p_b

        result = {
        }
        result.update({
            "q": q_b.cpu().numpy(),
            "p": p_b.cpu().numpy(),
            "E_median": np.array(E_med[0]),
            "E_samples": E_s.detach().cpu().numpy(),
            "neighbor_indices": idxs,
        })
        self.global_q.append(q_b.cpu().numpy())
        self.global_e_median.append(E_s.detach().cpu().numpy())

        self.serializable_result_list.append({
            "q": result["q"].tolist(),  # 将 NumPy 数组转换为列表
            "p": result["p"].tolist(),
            "E_median": result["E_median"].tolist(),
            "E_samples": result["E_samples"].tolist(),
            "neighbor_indices": result["neighbor_indices"]  # 假设是普通的列表或可序列化数据
        })
        return result

    def _knn(self, z_cpu):
        """
        z: [B, d] on device; faiss需要 CPU float32
        返回：indices [B, K], sims [B, K] (内积相似度，越大越近)
        """
        sims, idxs = self.index.search(z_cpu, self.K)  # sims: [B, K]
        return idxs, sims

    @torch.no_grad()
    def _weighted_cdf(self, E_neighbors: torch.Tensor, E_query: torch.Tensor,
                      z: ArrayLike, Z_neighbors: torch.Tensor) -> torch.Tensor:
        """
        可选的距离加权分位数：基于余弦距离设置权重。
        """
        if not self.use_weighted_knn:
            return ecdf_quantile(E_neighbors, E_query, weights=None)

        # 计算权重：w_i ∝ exp(-d^2 / sigma^2)，d = ||z - zi||
        # 注意：Z_neighbors: [K, d], z: [d]
        with torch.no_grad():
            d = torch.cdist(z.unsqueeze(0), Z_neighbors.unsqueeze(0)).squeeze(0)  # [K]
            sigma = d.median() + 1e-12
            w = torch.exp(-(d / (sigma + 1e-12))**2)  # [K]
            p = ecdf_quantile(E_neighbors, E_query, weights=w)
            return p

    def save_results(self):
        serializable_result_path = os.path.join(self.store_dir, "serializable_results.json")
        with open(serializable_result_path, "w") as f:
            json.dump(self.serializable_result_list, f, indent=4)
        print(f"Results saved to {serializable_result_path}\n")

        global_test_result_path = os.path.join(self.store_dir, "global_test_results.json")
        self.test_global_result["test_global_q"] = statistics.mean(self.global_q)
        self.test_global_result["test_global_e"] = statistics.mean(self.global_e_median)
        with open("global_test_result_path", "w") as file:
            json.dump(self.test_global_result, file, indent=4)
        print(f"Results saved to {global_test_result_path}\n")


# 与model_interfac区别在于，此类只用于加载policy_interface，取代原本的get_actio而调用自身的KNNConfidence计算可信度
class ReliabilityTester:
    def __init__(self, model_id, epoch):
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
        ckpt_dir = osp.join(model_work_dir, model_id, self.shared_configs["ckpt_dir_name"])

        if epoch == -1:
            ckpt_path = osp.join(ckpt_dir, "last.ckpt")
        else:
            ckpt_path = osp.join(ckpt_dir, f"model_epoch_{epoch}.ckpt")
        assert (osp.isfile(ckpt_path)), common.print_error("The epoch version of model doesn't exist.")
        config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))

        assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
        config_path = config_path[0]
        common.print_info(f"Using config from file {config_path}")
        self.config_path = config_path
        self.config = common.load_omega_config(config_path)

        config_name = osp.basename(config_path)
        if "left" in config_name:
            self.arm_id = "left"
        elif "right" in config_name:
            self.arm_id = "right"
        elif "dual" in config_name:
            self.arm_id = "dual"
        else:
            common.print_error(f"Config_name doesn't have a prefix included in left/right/dual.")
            return

        if not osp.exists(ckpt_path):
            raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")

        assert self.config["predict_mode"] == "classic"

        self.dp_policy = PolicyInterface(self.config, "")
        self.dp_policy.load(ckpt_path)

        self.obs_deque = collections.deque(maxlen=self.config["obs_horizon"])

        # get the save path
        shared_configs = common.load_omega_config("shared")
        data_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["train_dir_name"])
        store_dir = osp.join(data_path, f"{self.config['model_id']}")

        self.knn_confidence = KNNConfidence(self.config,
                                            epoch,
                                            store_dir,
                                            self.dp_policy,
                                            64,
                                            3,
                                            False)
        self.skip_counter = 0
        self.obs_horizon = self.config["obs_horizon"]
        self.action_horizon = self.config["action_horizon"]

        common.print_info(f"Created policy interface for {model_id}")

    def get_reliability(self, observation):
        observation = self.dp_policy.get_one_observation_from_frame(observation)
        if len(self.obs_deque) == 0:
            self.obs_deque.extend([observation] * self.obs_horizon)
        else:
            self.obs_deque.append(observation)
        if self.skip_counter < self.action_horizon:
            self.skip_counter += 1
            return None
        else:
            result = self.knn_confidence.infer(self.obs_deque)
            self.skip_counter = 0
            return result


    def get_config_path(self):
        return self.config_path

    def get_arm_id(self):
        return self.arm_id

    def save_results(self):
        self.knn_confidence.save_results()