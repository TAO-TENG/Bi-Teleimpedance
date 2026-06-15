#!/usr/bin/env python3
import os
import os.path as osp
import click
import glob
import torch
import torch.nn as nn
from dp.policy_interface import PolicyInterface
from dp.policy_dataset import DiffusionPolicyDataset
from mpl_tools import common, data_processing
import numpy as np
from torchvision import transforms
from tqdm.auto import tqdm
import faiss
from utils import utils_stats
from utils.utils_stats import l2_normalize

def get_configs_ckpt(model_id, epoch):
    # get the yaml file and model ckpt_path by searching inside the /model dir
    # according to the model_id and epoch specified
    shared_configs = common.load_omega_config("shared")
    model_work_dir = osp.join(
        osp.expanduser(shared_configs["workspace"]), shared_configs["model_dir_name"]
    )
    model_dirs = os.listdir(model_work_dir)
    assert len(model_dirs) > 0, common.print_error("Model dir can not be none")
    common.print_info(f"Found models in {model_dirs}")

    if model_id not in model_dirs:
        common.print_error(f"Model id {model_id} undefined")
        exit(-1)

    ckpt_dir = osp.join(model_work_dir, model_id, shared_configs["ckpt_dir_name"])

    if epoch == -1:
        ckpt_path = osp.join(ckpt_dir, "last.ckpt")
    else:
        ckpt_path = osp.join(ckpt_dir, f"model_epoch_{epoch}.ckpt")
    assert (osp.isfile(ckpt_path)), common.print_error("The epoch version of model doesn't exist.")

    config_path = glob.glob(osp.join(ckpt_dir, "*.yaml"))

    assert len(config_path) == 1, common.print_error("Config path should only contain one yaml file")
    config_path = config_path[0]
    common.print_info(f"Using config from file {config_path}")
    configs = common.load_omega_config(config_path)
    assert (configs["predict_mode"] == "classic")
    if not osp.exists(ckpt_path):
        raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")

    return configs, ckpt_path

def get_dataloader(configs):
    shared_configs = common.load_omega_config("shared")
    data_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["data_dir_name"])
    train_id = 0 if "train_id" not in configs else configs["train_id"]
    train_data_path = osp.join(data_path, f"{configs['model_class']}_train_{train_id}")
    train_episode_list = common.get_episode_directories(train_data_path)
    batch_size = configs["batch_size"]
    def get_train_data_loader(batch_size, is_for_eval=True):
        train_data = {"episodes": {"frames": []}, "meta": {"episode_ends": []}}
        common.print_info("Loading training data ...")

        episode_count = 0
        frame_count = 0
        num_workers = max(1, int(os.cpu_count()))
        for i, episode_folder_path in enumerate(train_episode_list):
            image_memmap_file = osp.join(episode_folder_path, "images.dat")
            image_memmap_meta_file = osp.join(episode_folder_path, "images.meta")
            if osp.exists(image_memmap_file) and osp.exists(image_memmap_meta_file):
                load_image = False
                common.print_info(f"Memmap files for {episode_folder_path} exist, skip loading images")
            else:
                load_image = True
                common.print_info(f"Memmap files for {episode_folder_path} do not exist, will load images")

            data = common.iterate_pkl(episode_folder_path, load_image, skip_frames=configs["data_skip_frames"], workers=num_workers)

            if len(data) == 0:
                common.print_warning(f"{i} | {episode_folder_path} contains no data")
                continue

            data_length = len(data)
            frame_count += data_length

            stacked_data = get_stacked_observation_from_episode(configs, data, load_image)

            if load_image:
                stacked_images = stacked_data["images"].numpy()
                frame_shape = stacked_images.shape
                memmap_array = np.memmap(image_memmap_file, dtype=np.float32, mode="w+", shape=frame_shape)
                memmap_array[:] = stacked_images
                memmap_array.flush()

                with open(image_memmap_meta_file, "w") as f:
                    f.write(str(frame_shape))
                del stacked_data["images"]
            else:
                with open(image_memmap_meta_file, "r") as f:
                    frame_shape = eval(f.readline().strip())

            stacked_data["image_memmap_meta"] = {"file_path": image_memmap_file, "shape": frame_shape}
            train_data["episodes"]["frames"].append(stacked_data)

            if len(train_data["meta"]["episode_ends"]) == 0:
                train_data["meta"]["episode_ends"].append(data_length)
            else:
                train_data["meta"]["episode_ends"].append(data_length + train_data["meta"]["episode_ends"][-1])

            common.print_info(f"{i} | Loaded {data_length} data from {episode_folder_path}")
            episode_count += 1

        common.print_info(f"All {episode_count} episodes ({frame_count} frames) data loaded for training")

        common_transforms = [
            transforms.Resize(
                (configs["image_input_height"], configs["image_input_width"]),
                interpolation=transforms.InterpolationMode.BILINEAR,
                antialias=True,
            ),
            transforms.Lambda(lambda x: x.clamp(0, 1)),
            transforms.Normalize(mean=[0.5] * 3, std=[0.5] * 3),
        ]
        bgr_transforms = common_transforms.copy()

        depth_transforms = common_transforms

        bgr_preprocess = transforms.Compose(bgr_transforms)
        depth_preprocess = transforms.Compose(depth_transforms)

        train_dataset = DiffusionPolicyDataset(
            configs, data=train_data, bgr_preprocess=bgr_preprocess, depth_preprocess=depth_preprocess
        )

        dataloader = torch.utils.data.DataLoader(
            train_dataset,
            batch_size=batch_size,
            num_workers=num_workers,
            shuffle=not is_for_eval,
            pin_memory=True,
            persistent_workers=True,
        )
        return dataloader
    return get_train_data_loader(batch_size)

#-------------------------------obs encoding-------------------------------#
def get_stacked_observation_from_episode(configs, episode_data, load_image=False):
    assert configs["action_type"] in ["joint", "ee_pose", "joint_wrench", "ee_pose_wrench"]
    suffix = configs["action_type"]
    a_max = np.array(configs["action_max_" + suffix])
    a_min = np.array(configs["action_min_" + suffix])
    assert len(a_min) == len(a_max) == configs["action_dim_" + suffix]

    q_max = np.array(configs["joint_positions_max"])
    q_min = np.array(configs["joint_positions_min"])
    assert len(q_max) == len(q_min) == configs["joint_position_input_size"]

    x_max = np.array(configs["ee_poses_max"])
    x_min = np.array(configs["ee_poses_min"])
    assert len(x_min) == len(x_max) == configs["ee_poses_input_size"]

    w_max = np.array(configs["ee_wrenches_max"])
    w_min = np.array(configs["ee_wrenches_min"])
    assert len(w_max) == len(w_min) == configs["ee_wrenches_input_size"]

    obs_data = {}
    keys = episode_data[0].keys()

    if load_image:
        obs_data["images"] = get_image_observations_from_episode(configs, episode_data)
    if "point_clouds_sequence" in configs:
        obs_data["point_clouds"] = get_point_cloud_observations_from_episode(configs, episode_data)

    for key in keys:
        if key == "joint_positions":
            obs_data[key] = np.stack(
                [data_processing.normalize_array(d[key], q_min, q_max) for d in episode_data]
            )
        elif key == "ee_poses":
            ee_poses = [d[key] for d in episode_data]
            obs_data[key] = np.stack(
                [data_processing.normalize_array(ee_pose, x_min, x_max) for ee_pose in ee_poses]
            )
        elif key == "ee_wrenches":
            obs_data[key] = np.stack(
                [data_processing.normalize_array(d[key], w_min, w_max) for d in episode_data]
            )
        elif key == "control":
            combined_actions = []
            for d in episode_data:
                normalized_a = data_processing.normalize_array(d[key], a_min[:-1], a_max[:-1])
                completeness = d["completeness"]
                combined = np.append(normalized_a, completeness)
                combined_actions.append(combined)
            obs_data[key] = np.stack(combined_actions)

    return obs_data

def fill_image_tensor_list(configs, frame_data):
    common_transforms = [
        transforms.Resize(
            (configs["image_input_height"], configs["image_input_width"]),
            interpolation=transforms.InterpolationMode.BILINEAR,
            antialias=True,
        ),
        transforms.Lambda(lambda x: x.clamp(0, 1)),
        transforms.Normalize(mean=[0.5] * 3, std=[0.5] * 3),
    ]
    bgr_transforms = common_transforms.copy()

    depth_transforms = common_transforms

    bgr_preprocess = transforms.Compose(bgr_transforms)
    depth_preprocess = transforms.Compose(depth_transforms)

    image_tensor_list = []
    camera_index = 0
    for k, v in frame_data.items():
        if "camera" in k:
            if k not in configs["cameras_sequence"]:
                continue

            # Make sure the order is kept. The camera keys should be like 'camera_1, camera_2 ...'
            current_index = k.split("_")[-1]
            assert int(current_index) > camera_index
            camera_index = int(current_index)

            if len(v.shape) == 2:
                v = np.stack([v] * 3, axis=-1).astype(np.float32)
                v = v / configs["depth_limit"]
                v = torch.tensor(v, dtype=torch.float32).permute(2, 0, 1)
                v = depth_preprocess(v)
            else:
                v = v / 255.0
                v = torch.tensor(v, dtype=torch.float32).permute(2, 0, 1)
                v = bgr_preprocess(v)
            image_tensor_list.append(v)

    assert len(image_tensor_list) == len(configs["cameras_sequence"])
    return image_tensor_list

def get_image_observations_from_episode(configs, episode_data):
    import concurrent

    # The one channel depth image is duplicated to 3 channels
    stacked_image_tensor = torch.zeros(
        (
            len(episode_data),
            len(configs["cameras_sequence"]),
            3,
            configs["image_input_height"],
            configs["image_input_width"],
        ),
        dtype=torch.float32,
    )

    def process_bgr(data):
        image_list = fill_image_tensor_list(configs, data)
        bgr = torch.stack(image_list, dim=0)

        if configs["debug"] and configs["show_image"]:
            grid_image = data_processing.create_image_grid(bgr)
            data_processing.visualize_image_with_cv2(grid_image, "After processing")

        return bgr

    num_workers = max(1, int(os.cpu_count()))
    with concurrent.futures.ThreadPoolExecutor(max_workers=num_workers) as executor:
        future_to_data = {executor.submit(process_bgr, e): (e, i) for i, e in enumerate(episode_data)}
        for future in concurrent.futures.as_completed(future_to_data):
            d, i = future_to_data[future]
            stacked_image_tensor[i] = future.result()

    return stacked_image_tensor

def shuffle_point_torch(point_cloud):
        B, N, C = point_cloud.shape
        indices = torch.randperm(N)
        return point_cloud[:, indices]

def pad_point_torch(point_cloud, num_points):
        B, N, C = point_cloud.shape
        device = point_cloud.device
        if num_points > N:
            num_pad = num_points - N
            pad_points = torch.zeros(B, num_pad, C).to(device)
            point_cloud = torch.cat([point_cloud, pad_points], dim=1)
            point_cloud = shuffle_point_torch(point_cloud)
        return point_cloud

def uniform_sampling_torch(point_cloud, num_points):
    N, C = point_cloud.shape
    # pad if num_points > N
    if num_points == N:
        return point_cloud
    if num_points > N:
        return pad_point_torch(point_cloud, num_points)

    # random sampling
    indices = torch.randperm(N)[:num_points]
    sampled_points = point_cloud[indices]
    return sampled_points

def fill_point_cloud_tensor_list(configs, frame_data):
    num_points = configs["point_cloud"]["num_points"]
    point_cloud_tensor_list = []
    camera_index = 0
    for k, v in frame_data.items():
        if "point_cloud" in k:
            # Make sure the order is kept. The camera keys should be like 'point_cloud_1, point_cloud_2 ...'
            current_index = k.split("_")[-1]
            assert int(current_index) > camera_index
            camera_index = int(current_index)

            v = uniform_sampling_torch(v, num_points)
            v = torch.tensor(v, dtype=torch.float32)
            point_cloud_tensor_list.append(v)

    assert len(point_cloud_tensor_list) == len(configs["point_clouds_sequence"])
    return point_cloud_tensor_list

def get_point_cloud_observations_from_episode(configs, episode_data):
    import concurrent

    # The one channel depth image is duplicated to 3 channels
    stacked_point_cloud_tensor = torch.zeros(
        (
            len(episode_data),
            len(configs["point_clouds_sequence"]),
            configs["point_cloud"]["num_points"],
            3 if not configs["point_cloud"]["use_pc_color"] else 6,
        ),
        dtype=torch.float32,
    )

    def process_pc(data):
        point_cloud_list = fill_point_cloud_tensor_list(configs, data)
        point_clouds = torch.stack(point_cloud_list, dim=0)
        return point_clouds

    num_workers = max(1, int(os.cpu_count()))
    with concurrent.futures.ThreadPoolExecutor(max_workers=num_workers) as executor:
        future_to_data = {executor.submit(process_pc, e): (e, i) for i, e in enumerate(episode_data)}
        for future in concurrent.futures.as_completed(future_to_data):
            d, i = future_to_data[future]
            stacked_point_cloud_tensor[i] = future.result()

    return stacked_point_cloud_tensor

def condition_encoding(batch_data, model_interface, nets):
    with torch.no_grad():
        if model_interface.configs["predict_mode"] == "include_prior_actions":
            obs_horizon = model_interface.configs["traj_inpainting_params"]["obs_horizon"]
        elif model_interface.configs["predict_mode"] == "classic":
            obs_horizon = model_interface.configs["obs_horizon"]
        else:
            raise ValueError("The predict mode must either be classic or include_prior_actions!")
        features = []
        if "joint_positions" in batch_data.keys():
            joint_position_obs = batch_data["joint_positions"][:, : obs_horizon].to(model_interface.device)
            joint_position_features = nets["q_encoder"](joint_position_obs.flatten(end_dim=1))
            joint_position_features = joint_position_features.reshape(*joint_position_obs.shape[:2], -1)
            features.append(joint_position_features)

        if "ee_poses" in batch_data.keys():
            ee_pose_obs = batch_data["ee_poses"][:, : obs_horizon].to(model_interface.device)
            ee_pose_features = nets["x_encoder"](ee_pose_obs.flatten(end_dim=1))
            ee_pose_features = ee_pose_features.reshape(*ee_pose_obs.shape[:2], -1)
            features.append(ee_pose_features)

        if "ee_wrenches" in batch_data.keys():
            ee_wrench_obs = batch_data["ee_wrenches"][:, : obs_horizon].to(model_interface.device)
            ee_wrench_features = nets["w_encoder"](ee_wrench_obs.flatten(end_dim=1))
            ee_wrench_features = ee_wrench_features.reshape(*ee_wrench_obs.shape[:2], -1)
            features.append(ee_wrench_features)

        if "images" in batch_data.keys():
            image_obs = batch_data["images"][:, : obs_horizon].to(model_interface.device)

            # For each image in images, its shape is [batch_size, obs_horizon, C, H, W]
            images = [image_obs[:, :, i] for i in range(image_obs.shape[2])]
            image_features = [nets["image_encoder"][i](image.flatten(end_dim=1)) for i, image in enumerate(images)]
            image_features = torch.stack(image_features, dim=2)
            image_features = image_features.reshape(*image_obs.shape[:2], -1)
            features.append(image_features)

        if "point_clouds" in batch_data.keys():
            if "point_clouds_sequence" in model_interface.configs:
                pc_obs = batch_data["point_clouds"][:, : obs_horizon].to(model_interface.device)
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

    return obs_cond

#----------------------------energy calculation-----------------------------#
def calculate_energy(obs_cond, time_step, policy_interface, nets, batch_data):
    with torch.no_grad():
        batch_size = batch_data["control"].shape[0]
        time_array = torch.full((batch_size,), time_step, dtype=torch.float32, device=policy_interface.device)
        real_action = batch_data["control"].to(policy_interface.device)
        noise_prediction_net = nets["noise_prediction_net"](real_action, time_array, global_cond=obs_cond)
        energy = 0.5 * (noise_prediction_net ** 2).sum(dim=(1, 2))
        assert energy.size(0) == batch_size and energy.dim() == 1
        energy = energy.detach().to("cpu").numpy().astype('float32')
    return energy

#--------------------norm_cond and energy calculation----------------------#
def calculate_norm_cond_energy(time_step, policy_interface, dataloader):
    nets = policy_interface.network.ema_net_module_dict
    nets.eval()
    cond_list = []
    energy_list = []
    with torch.no_grad():
        with tqdm(dataloader, desc="Batch:calculating cond", leave=False) as epoch_data:
            for batch_data in epoch_data:
                obs_cond = condition_encoding(batch_data, policy_interface, nets)
                energy_numpy = calculate_energy(obs_cond, time_step, policy_interface, nets, batch_data)
                energy_list.append(energy_numpy)
                cond_list.append(obs_cond.detach().to("cpu").numpy().astype('float32'))

    all_cond = np.concatenate(cond_list, axis=0) # [n*b, cond_dim]
    cond_global_mean = all_cond.mean(axis=0) # [cond_dim]
    cond_global_std = all_cond.std(axis=0) #[cond_dim]
    cond_norm_stack = l2_normalize(all_cond, cond_global_mean, cond_global_std)
    # cond_norm_stack = (all_cond - cond_global_mean) / (cond_global_std + 1e-8) # [n*b, cond_dim]
    # # l2 normalize
    # cond_l2 = np.linalg.norm(cond_norm_stack, ord=2, axis=1, keepdims=True) # [n*b]
    # cond_l2 = np.clip(cond_l2, a_min=1e-12, a_max=None) # [n*b]
    # cond_norm_stack = cond_norm_stack / cond_l2 # [n*b, x_dim]
    # cond_norm_stack = cond_norm_stack.astype("float32") # [n*b, x_dim]
    energy_stack = np.concatenate(energy_list, axis=0)
    assert (len(energy_stack.shape) == 1)
    assert (len(cond_norm_stack.shape) == 2)
    return cond_norm_stack, energy_stack, cond_global_mean, cond_global_std

@click.command()
@click.option("-i", "--model_id", type=str, default="", help="The id of the model to use.")
@click.option("-e", "--epoch", type=int, default=-1, help="The epoch of the model to use.")
@click.option("--gpu_id", "-g", type=int, default=0, help="ID of the GPU used. 0 means using the default.")
def main(model_id, epoch,  gpu_id):
    print("This paragram will use the selected model in ~/ws/model and its corresponding dataset"
          " in ~/ws/data to calculate the energy.\n")
    print("The index of the normalized cond, the energy, the normalized cond and the [mad,iqr] will "
          "be saved at ~/ws/train/model_id/")
    configs, ckpt_path = get_configs_ckpt(model_id, epoch)
    assert configs["train_energy"]
    policy_interface = PolicyInterface(configs, "")
    policy_interface.load(ckpt_path)
    data_loader = get_dataloader(configs)
    cond_norm_stack, energy_stack, cond_global_mean, cond_global_std = (
        calculate_norm_cond_energy(0.0, policy_interface, data_loader))
    # Calculate and store statistical information of the training data
    d = cond_norm_stack.shape[1]
    if gpu_id and faiss.get_num_gpus() > 0:
        res = faiss.StandardGpuResources()
        index_flat = faiss.IndexFlatIP(d)
        index = faiss.index_cpu_to_gpu(res, gpu_id, index_flat)
    else:
        index = faiss.IndexFlatIP(d)
    # get the save path
    shared_configs = common.load_omega_config("shared")
    data_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["train_dir_name"])
    save_dir = osp.join(data_path, f"{configs['model_id']}")

    # create index
    suffix = "last" if epoch == -1 else str(epoch)
    index.add(cond_norm_stack)
    faiss.write_index(faiss.index_gpu_to_cpu(index) if hasattr(faiss, "index_gpu_to_cpu") else index,
                      os.path.join(save_dir, f"knn_{suffix}.index"))
    np.save(os.path.join(save_dir, f"energy_{suffix}.npy"), energy_stack)
    np.save(os.path.join(save_dir, f"cond_norm_{suffix}.npy"), cond_norm_stack)

    # calculate the statistical information and save
    energy_torch = torch.from_numpy(energy_stack)
    _, mad, iqr = utils_stats.robust_location_scale(energy_torch)
    np.save(os.path.join(save_dir, f"E_stats_{suffix}.npy"),
            np.array([mad.item(), iqr.item()], dtype=np.float32))
    np.savez(os.path.join(save_dir, f"cond_stats_{suffix}.npz"),
             mean=cond_global_mean.astype('float32'), std=cond_global_std.astype('float32'))
    common.print_info(f"Saved index and arrays to {save_dir}. N={cond_norm_stack.shape[0]}, dim={d}")

if __name__ == "__main__":
    main()