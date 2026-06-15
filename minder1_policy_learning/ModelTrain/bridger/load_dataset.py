from mpl_tools import common, data_processing
import numpy as np
import os
import glob
import torch.nn as nn
from torchvision import transforms
import torch
from bridger.bridger_dataset import BridgerPolicyDataset
from bridger.network.pretrained_encoder import PretrainedEncoder
import os.path as osp


def load_pretrained_encoders(device):
    shared_config = common.load_omega_config("shared")
    model_work_dir = osp.join(os.environ.get("HOME"), "openmind_model")
    ckpt_path = osp.join(model_work_dir, shared_config["model_dir_name"], "last.ckpt")
    config_path = glob.glob(osp.join(model_work_dir, shared_config["model_dir_name"], "*.yaml"))
    assert len(config_path) == 1
    config_path = config_path[0]

    if not osp.exists(ckpt_path):
        raise FileNotFoundError(f"Model checkpoint {ckpt_path} not found")

    if not osp.exists(config_path):
        config_path = "shared"
        common.print_warning(f"Config file {config_path} not found. Using the default config instead")
    else:
        common.print_info(f"Using config from file {config_path}")
    pretrained_encoders = PretrainedEncoder(config_path, device, ckpt_path)
    return pretrained_encoders


def transfer_nbatch(nbatch, model, device, has_grad):
    """
    :param nbatch: {'images':[batch_size, obs_horizon, camera_num, c, h, w],
                    'joint_positions':[batch_size, obs_horizon, 16],
                    'ee_poses':[batch_size, obs_horizon, 14], 'ee_wrenches':[batch_size, obs_horizon, 12],
                    'control':[batch_size, pred_horizon, action_dim]}
    :param model:
    :param device
    :return: nbatch_new: {'obs':[batch_size, obs_horizon*obs_dim], 'action':[batch_size, pred_horizon, action_dim]}
    """
    nbatch_new = {"obs": [], "action": nbatch["control"]}
    if has_grad:
        features = []
        if "joint_positions" in nbatch.keys():
            joint_position_obs = nbatch["joint_positions"][:, : model.configs["obs_horizon"]].to(device)
            joint_position_features = model.net_module_dict["q_encoder"](joint_position_obs.flatten(end_dim=1))
            joint_position_features = joint_position_features.reshape(
                *joint_position_obs.shape[:2],
                -1,
            ).flatten(start_dim=1)
            features.append(joint_position_features)
        if "ee_poses" in nbatch.keys():
            ee_pose_obs = nbatch["ee_poses"][:, : model.configs["obs_horizon"]].to(device)
            ee_pose_features = model.net_module_dict["x_encoder"](ee_pose_obs.flatten(end_dim=1))
            ee_pose_features = ee_pose_features.reshape(
                *ee_pose_obs.shape[:2],
                -1,
            ).flatten(start_dim=1)
            features.append(ee_pose_features)
        if "ee_wrenches" in nbatch.keys():
            ee_wrench_obs = nbatch["ee_wrenches"][:, : model.configs["obs_horizon"]].to(device)
            ee_wrench_features = model.net_module_dict["w_encoder"](ee_wrench_obs.flatten(end_dim=1))
            ee_wrench_features = ee_wrench_features.reshape(
                *ee_wrench_obs.shape[:2],
                -1,
            ).flatten(start_dim=1)
            features.append(ee_wrench_features)
        if "images" in nbatch.keys():
            image_obs = nbatch["images"][:, : model.configs["obs_horizon"]].to(device)
            # For each image in images, its shape is [batch_size, obs_horizon, C, H, W]
            images = [image_obs[:, :, i] for i in range(image_obs.shape[2])]
            image_features = [
                model.net_module_dict["image_encoder"][i](image.flatten(end_dim=1)) for i, image in enumerate(images)
            ]
            image_features = torch.stack(image_features, dim=2)
            image_features = image_features.reshape(*image_obs.shape[:2], -1).flatten(start_dim=1)
            features.append(image_features)
        if "point_clouds" in nbatch.keys():
            if "point_clouds_sequence" in model.configs:
                pc_obs = nbatch["point_clouds"][:, : model.configs["obs_horizon"]].to(device)
                # For each point_cloud in point_clouds, its shape is [batch_size, obs_horizon, point_nums, C]
                point_clouds = [pc_obs[:, :, i] for i in range(pc_obs.shape[2])]
                pc_features = [model.net_module_dict["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1)) for i, point_cloud in enumerate(point_clouds)]
                pc_features = torch.stack(pc_features, dim=2)
                pc_features = pc_features.reshape(*pc_obs.shape[:2], -1).flatten(start_dim=1)
                features.append(pc_features)
    else:
        with torch.no_grad():
            features = []
            if "joint_positions" in nbatch.keys():
                joint_position_obs = nbatch["joint_positions"][:, : model.configs["obs_horizon"]].to(device)
                joint_position_features = model.net_module_dict["q_encoder"](joint_position_obs.flatten(end_dim=1))
                joint_position_features = joint_position_features.reshape(
                    *joint_position_obs.shape[:2],
                    -1,
                ).flatten(start_dim=1)
                features.append(joint_position_features)
            if "ee_poses" in nbatch.keys():
                ee_pose_obs = nbatch["ee_poses"][:, : model.configs["obs_horizon"]].to(device)
                ee_pose_features = model.net_module_dict["x_encoder"](ee_pose_obs.flatten(end_dim=1))
                ee_pose_features = ee_pose_features.reshape(
                    *ee_pose_obs.shape[:2],
                    -1,
                ).flatten(start_dim=1)
                features.append(ee_pose_features)
            if "ee_wrenches" in nbatch.keys():
                ee_wrench_obs = nbatch["ee_wrenches"][:, : model.configs["obs_horizon"]].to(device)
                ee_wrench_features = model.net_module_dict["w_encoder"](ee_wrench_obs.flatten(end_dim=1))
                ee_wrench_features = ee_wrench_features.reshape(
                    *ee_wrench_obs.shape[:2],
                    -1,
                ).flatten(start_dim=1)
                features.append(ee_wrench_features)
            if "images" in nbatch.keys():
                image_obs = nbatch["images"][:, : model.configs["obs_horizon"]].to(device)
                # For each image in images, its shape is [batch_size, obs_horizon, C, H, W]
                images = [image_obs[:, :, i] for i in range(image_obs.shape[2])]
                image_features = [
                    model.net_module_dict["image_encoder"][i](image.flatten(end_dim=1)) for i, image in
                    enumerate(images)
                ]
                image_features = torch.stack(image_features, dim=2)
                image_features = image_features.reshape(*image_obs.shape[:2], -1).flatten(start_dim=1)
                features.append(image_features)
            if "point_clouds" in nbatch.keys():
                if "point_clouds_sequence" in model.configs:
                    pc_obs = nbatch["point_clouds"][:, : model.configs["obs_horizon"]].to(device)
                    # For each point_cloud in point_clouds, its shape is [batch_size, obs_horizon, point_nums, C]
                    point_clouds = [pc_obs[:, :, i] for i in range(pc_obs.shape[2])]
                    pc_features = [model.net_module_dict["point_cloud_encoder"][i](point_cloud.flatten(end_dim=1)) for
                                   i, point_cloud in enumerate(point_clouds)]
                    pc_features = torch.stack(pc_features, dim=2)
                    pc_features = pc_features.reshape(*pc_obs.shape[:2], -1).flatten(start_dim=1)
                    features.append(pc_features)

    obs_features = torch.cat(features, dim=-1)
    nbatch_new["obs"] = obs_features
    return nbatch_new


class BridgerDatasetInterface:
    def __init__(self, model_name = "vae", device = None, prior_id = None, train_id = None, config = None):
        self.shared_configs = common.load_omega_config("shared")
        # Load config of the prior model
        if model_name == "bridger" and prior_id:
            shared_configs = common.load_omega_config("shared")
            train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
            train_folders = os.listdir(train_ws)
            if prior_id not in train_folders:
                common.print_warning(f"Given prior model folder '{prior_id}' is not in known train folders:\n {train_folders}")
                exit(-1)
            ckpt_load_path = osp.join(train_ws, prior_id, shared_configs["ckpt_dir_name"])
            config_load_path = glob.glob(osp.join(ckpt_load_path, "*.yaml"))
            assert len(config_load_path) == 1, common.print_error(
                f"There should be only 1 config file in {ckpt_load_path}")
            config_load_path = config_load_path[0]
            common.print_info(f"Found config {config_load_path} to serve as source distribution")
            self.configs = common.load_omega_config(config_load_path)
            # model_work_dir = osp.join(os.environ.get("HOME"), "openmind_model")
            # config_path = glob.glob(osp.join(model_work_dir, shared_configs["model_dir_name"], "*.yaml"))
            # assert len(config_path) == 1
            # config_path = config_path[0]
            # self.configs = common.load_omega_config(config_path)
        elif model_name == "vae":
            self.configs = common.load_omega_config("vae")
        else:
            common.print_error("The arg model_name for BridgerDatasetInterface should be either 'bridger' or 'vae'")

        if "point_clouds_sequence" in self.configs:
            self.num_points = self.configs["point_cloud"]["num_points"]

        self.action_dim = self.configs["action_dim"]
        self.action_horizon = self.configs["action_horizon"]
        self.obs_horizon = self.configs["obs_horizon"]

        self.a_max = np.array(self.configs["action_max"])
        self.a_min = np.array(self.configs["action_min"])
        assert len(self.a_min) == len(self.a_max) == self.configs["action_dim"]

        self.q_max = np.array(self.configs["joint_positions_max"])
        self.q_min = np.array(self.configs["joint_positions_min"])
        assert len(self.q_max) == len(self.q_min) == self.configs["joint_position_input_size"]

        self.x_max = np.array(self.configs["ee_poses_max"])
        self.x_min = np.array(self.configs["ee_poses_min"])
        assert len(self.x_min) == len(self.x_max) == self.configs["ee_poses_input_size"]

        self.w_max = np.array(self.configs["ee_wrenches_max"])
        self.w_min = np.array(self.configs["ee_wrenches_min"])
        assert len(self.w_max) == len(self.w_min) == self.configs["ee_wrenches_input_size"]

        data_path = osp.join(osp.expanduser(self.shared_configs["workspace"]), self.shared_configs["data_dir_name"])
        self.train_id = 0 if train_id is None else train_id
        self.train_data_path = osp.join(data_path, f"{config['model_class']}_train_{self.train_id}")
        self.train_episode_list = common.get_episode_directories(self.train_data_path)
        self.device = device

        common_transforms = [
            transforms.Resize(
                (self.configs["image_input_height"], self.configs["image_input_width"]),
                interpolation=transforms.InterpolationMode.BILINEAR,
                antialias=True,
            ),
            transforms.Lambda(lambda x: x.clamp(0, 1)),
            transforms.Normalize(mean=[0.5] * 3, std=[0.5] * 3),
        ]
        bgr_transforms = common_transforms.copy()
        bgr_transforms.insert(1, transforms.ColorJitter(brightness=.1, hue=.05))
        depth_transforms = common_transforms
        self.bgr_preprocess = transforms.Compose(bgr_transforms)
        self.depth_preprocess = transforms.Compose(depth_transforms)


        if self.configs["debug"]:
            self.num_workers = 1
        else:
            self.num_workers = max(1, int(os.cpu_count()))
        common.print_info(f"Using {self.num_workers} workers")

    def get_stacked_observation_from_episode(self, episode_data, load_image=False):
        """
        For camera images, the stacked observation ndarray is of shape (episode_len, h, w, c)

        :param episode_data:
        :param load_image: If loading data for training, you can set load_image to 'false'
                           to avoid running out of RAM
        :return:
        """
        obs_data = {}
        keys = episode_data[0].keys()

        if load_image:
            obs_data["images"] = self._get_image_observations_from_episode(episode_data)
        if "point_clouds_sequence" in self.configs:
            obs_data["point_clouds"] = self._get_point_cloud_observations_from_episode(episode_data)
        for key in keys:
            if key == "joint_positions":
                obs_data[key] = np.stack(
                    [data_processing.normalize_array(d[key], self.q_min, self.q_max) for d in episode_data]
                )
            elif key == "ee_poses":
                ee_poses = [data_processing.standardize_quaternion(d[key]) for d in episode_data]
                obs_data[key] = np.stack(
                    [data_processing.normalize_array(ee_pose, self.x_min, self.x_max) for ee_pose in ee_poses]
                )
            elif key == "ee_wrenches":
                obs_data[key] = np.stack(
                    [data_processing.normalize_array(d[key], self.w_min, self.w_max) for d in episode_data]
                )
            elif key == "control":
                combined_actions = []
                for d in episode_data:
                    normalized_a = data_processing.normalize_array(d[key], self.q_min, self.q_max)
                    completeness = d["completeness"]
                    combined = np.append(normalized_a, completeness)
                    combined_actions.append(combined)
                obs_data[key] = np.stack(combined_actions)
            elif key == "file_path" and not load_image:
                obs_data[key] = np.stack([d[key] for d in episode_data])

        return obs_data

    def _get_image_observations_from_episode(self, episode_data):
        """Rerun a torch.tensor with size of
        [len(episode_data), camera_num, image_channel, image_input_height, image_input_width]

        :param episode_data: A list of dicts, each dict contain a frame's data of the episode.
        :return:
        """
        import concurrent

        # The one channel depth image is duplicated to 3 channels
        stacked_image_tensor = torch.zeros(
            (
                len(episode_data),
                len(self.configs["cameras_sequence"]),
                3,
                self.configs["image_input_height"],
                self.configs["image_input_width"],
            ),
            dtype=torch.float32,
        )

        def process_bgr(data):
            image_list = self._fill_image_tensor_list(data)
            bgr = torch.stack(image_list, dim=0)

            if self.configs["debug"] and self.configs["show_image"]:
                grid_image = data_processing.create_image_grid(bgr)
                data_processing.visualize_image_with_cv2(grid_image, "After processing")

            return bgr

        with concurrent.futures.ThreadPoolExecutor(max_workers=self.num_workers) as executor:
            future_to_data = {executor.submit(process_bgr, e): (e, i) for i, e in enumerate(episode_data)}
            for future in concurrent.futures.as_completed(future_to_data):
                d, i = future_to_data[future]
                stacked_image_tensor[i] = future.result()

        return stacked_image_tensor

    def _fill_image_tensor_list(self, frame_data):
        """Processes a dictionary of frame data, converting numpy images into tensors and applying preprocessing.

        Iterates over items in `frame_data`, checking for keys that indicate camera data. For each camera,
        it ensures the sequence of cameras is maintained and processes the image data accordingly:
        - If the image is depth data (2D shape), it converts it to a 3-channel tensor, normalizes by a depth limit,
          and applies depth-specific preprocessing.
        - If the image is BGR data (more than 2D shape), it normalizes by 255, and applies BGR-specific preprocessing.

        Parameters:
            frame_data (dict): A dictionary where keys are camera identifiers (e.g., 'camera_1') and values are
                               numpy arrays representing image data.

        Returns:
            list: A list of preprocessed image tensors, one for each camera in shape [3, h, w].

        Raises:
            AssertionError: If the number of processed images does not match the expected number of cameras.
        """
        image_tensor_list = []
        camera_index = 0
        for k, v in frame_data.items():
            if "camera" in k:
                # Make sure the order is kept. The camera keys should be like 'camera_1, camera_2 ...'
                current_index = k.split("_")[-1]
                assert int(current_index) > camera_index
                camera_index = int(current_index)

                if len(v.shape) == 2:
                    v = np.stack([v] * 3, axis=-1).astype(np.float32)
                    v = v / self.configs["depth_limit"]
                    v = torch.tensor(v, dtype=torch.float32).permute(2, 0, 1)
                    v = self.depth_preprocess(v)
                else:
                    v = v / 255.0
                    v = torch.tensor(v, dtype=torch.float32).permute(2, 0, 1)
                    v = self.bgr_preprocess(v)
                image_tensor_list.append(v)

        assert len(image_tensor_list) == len(self.configs["cameras_sequence"])
        return image_tensor_list

    def get_train_data_loader(self, batch_size):
        train_data = {"episodes": {"frames": []}, "meta": {"episode_ends": []}}
        common.print_info("Loading training data ...")

        episode_count = 0
        frame_count = 0
        # for i, episode_folder in enumerate(self.train_episode_list):
        #     load_image = common.get_memory_usage_ratio() < 0.5
        #     data = common.iterate_pkl(episode_folder, load_image, workers=self.num_workers)
        #
        #     if len(data) == 0:
        #         common.print_warning(f"{i} | {episode_folder} contains no data")
        #         continue
        #
        #     data_length = len(data)
        #     frame_count += data_length
        #     train_data["episodes"]["frames"].append(self.get_stacked_observation_from_episode(data, load_image))
        #
        #     if len(train_data["meta"]["episode_ends"]) == 0:
        #         train_data["meta"]["episode_ends"].append(data_length)
        #     else:
        #         train_data["meta"]["episode_ends"].append(data_length + train_data["meta"]["episode_ends"][-1])
        #
        #     common.print_info(f"{i} | Loaded {data_length} data from {episode_folder}")
        #     episode_count += 1
        #
        # common.print_info(f"All {episode_count} episodes ({frame_count} frames) data loaded for training")

        for i, episode_folder_path in enumerate(self.train_episode_list):
            image_memmap_file = osp.join(episode_folder_path, "images.dat")
            image_memmap_meta_file = osp.join(episode_folder_path, "images.meta")
            if osp.exists(image_memmap_file) and osp.exists(image_memmap_meta_file):
                load_image = False
                common.print_info(f"Memmap files for {episode_folder_path} exist, skip loading images")
            else:
                load_image = True
                common.print_info(f"Memmap files for {episode_folder_path} do not exist, will load images")

            data = common.iterate_pkl(episode_folder_path, load_image, workers=self.num_workers)

            if len(data) == 0:
                common.print_warning(f"{i} | {episode_folder_path} contains no data")
                continue

            data_length = len(data)
            frame_count += data_length

            stacked_data = self.get_stacked_observation_from_episode(data, load_image)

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

        train_dataset = BridgerPolicyDataset(
            self.configs,
            data=train_data,
            bgr_preprocess=self.bgr_preprocess,
            depth_preprocess=self.depth_preprocess,
            device=self.device,
        )

        dataloader = torch.utils.data.DataLoader(
            train_dataset,
            batch_size=batch_size,
            num_workers=self.num_workers,
            shuffle=True,
            pin_memory=True,
            persistent_workers=True,
        )
        return dataloader

    def _get_point_cloud_observations_from_episode(self, episode_data):
        """Rerun a torch.tensor with size of
        [len(episode_data), point_clouds_nums, point_nums, point_feature_dim (3)]

        :param episode_data: A list of dicts, each dict contain a frame's data of the episode.
        :return:
        """
        import concurrent

        # The one channel depth image is duplicated to 3 channels
        stacked_point_cloud_tensor = torch.zeros(
            (
                len(episode_data),
                len(self.configs["point_clouds_sequence"]),
                self.configs["point_cloud"]["num_points"],
                3 if not self.configs["point_cloud"]["use_pc_color"] else 6,
            ),
            dtype=torch.float32,
        )

        def process_pc(data):
            point_cloud_list = self._fill_point_cloud_tensor_list(data)
            point_clouds = torch.stack(point_cloud_list, dim=0)
            return point_clouds

        with concurrent.futures.ThreadPoolExecutor(max_workers=self.num_workers) as executor:
            future_to_data = {executor.submit(process_pc, e): (e, i) for i, e in enumerate(episode_data)}
            for future in concurrent.futures.as_completed(future_to_data):
                d, i = future_to_data[future]
                stacked_point_cloud_tensor[i] = future.result()

        return stacked_point_cloud_tensor

    def _fill_point_cloud_tensor_list(self, frame_data):
        point_cloud_tensor_list = []
        camera_index = 0
        for k, v in frame_data.items():
            if "point_cloud" in k:
                # Make sure the order is kept. The camera keys should be like 'point_cloud_1, point_cloud_2 ...'
                current_index = k.split("_")[-1]
                assert int(current_index) > camera_index
                camera_index = int(current_index)

                v = self.uniform_sampling_torch(v, self.num_points)
                v = torch.tensor(v, dtype=torch.float32)
                point_cloud_tensor_list.append(v)

        assert len(point_cloud_tensor_list) == len(self.configs["point_clouds_sequence"])
        return point_cloud_tensor_list

    def uniform_sampling_torch(self, point_cloud, num_points):
        N, C = point_cloud.shape
        # padd if num_points > N
        if num_points == N:
            return point_cloud
        if num_points > N:
            return self.pad_point_torch(point_cloud, num_points)

        # random sampling
        indices = torch.randperm(N)[:num_points]
        sampled_points = point_cloud[indices]
        return sampled_points

    def pad_point_torch(self, point_cloud, num_points):
        B, N, C = point_cloud.shape
        device = point_cloud.device
        if num_points > N:
            num_pad = num_points - N
            pad_points = torch.zeros(B, num_pad, C).to(device)
            point_cloud = torch.cat([point_cloud, pad_points], dim=1)
            point_cloud = self.shuffle_point_torch(point_cloud)
        return point_cloud

    def shuffle_point_torch(self, point_cloud):
        B, N, C = point_cloud.shape
        indices = torch.randperm(N)
        return point_cloud[:, indices]