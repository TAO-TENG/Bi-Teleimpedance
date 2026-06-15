import collections
import os
import pickle
import shutil
import time

import numpy as np
import torch
import os.path as osp

from torchvision import transforms

from dp.policy_dataset import DiffusionPolicyDataset
from dp.policy_network import DiffusionPolicyNetwork

from mpl_tools import common, data_processing


__all__ = ["PolicyInterface"]


class PolicyInterface:
    def __init__(self, model_configs, run_id):
        """
        :param model_configs: OmegaConfig for the DP model.
        :param run_id:
        """
        self.shared_configs = common.load_omega_config("shared")
        self.configs = model_configs

        assert self.configs["action_type"] in ["joint", "ee_pose", "joint_wrench", "ee_pose_wrench"]
        self.suffix = self.configs["action_type"]
        self.a_max = np.array(self.configs["action_max_" + self.suffix])
        self.a_min = np.array(self.configs["action_min_" + self.suffix])
        assert len(self.a_min) == len(self.a_max) == self.configs["action_dim_" + self.suffix]

        self.q_max = np.array(self.configs["joint_positions_max"])
        self.q_min = np.array(self.configs["joint_positions_min"])
        assert len(self.q_max) == len(self.q_min) == self.configs["joint_position_input_size"]

        self.x_max = np.array(self.configs["ee_poses_max"])
        self.x_min = np.array(self.configs["ee_poses_min"])
        assert len(self.x_min) == len(self.x_max) == self.configs["ee_poses_input_size"]

        self.w_max = np.array(self.configs["ee_wrenches_max"])
        self.w_min = np.array(self.configs["ee_wrenches_min"])
        assert len(self.w_max) == len(self.w_min) == self.configs["ee_wrenches_input_size"]

        if "point_clouds_sequence" in self.configs:
            self.num_points = self.configs["point_cloud"]["num_points"]

        self.run_id = run_id
        if self.run_id == "" or self.run_id is None:
            common.print_info("Set policy interface in 'inference' mode")
            self._is_training = False
        else:
            common.print_info("Set policy interface in 'training' mode")
            self._is_training = True

        self.is_resumed = False
        if self._is_training:
            data_path = osp.join(osp.expanduser(self.shared_configs["workspace"]), self.shared_configs["data_dir_name"])
            self.train_id = 0 if "train_id" not in self.configs else self.configs["train_id"]
            self.train_data_path = osp.join(data_path, f"{self.configs['model_class']}_train_{self.train_id}")
            self.test_data_path = osp.join(data_path, f"{self.configs['model_class']}_test_{self.train_id}")

            train_path = osp.join(
                osp.expanduser(self.shared_configs["workspace"]),
                self.shared_configs["train_dir_name"],
                f"{self.run_id}",
            )
            self.model_save_path = osp.join(train_path, self.shared_configs["ckpt_dir_name"])

            if not osp.exists(self.model_save_path):
                os.makedirs(self.model_save_path)
                self._save_config()

                dataset_record_path = osp.join(
                    data_path, self.shared_configs["dataset_record_file"] + f"_{self.train_id}.md"
                )
                target_record_path = osp.join(
                    train_path, self.shared_configs["dataset_record_file"] + f"_{self.train_id}.md"
                )
                if osp.isfile(dataset_record_path):
                    shutil.copy(dataset_record_path, target_record_path)
                else:
                    common.print_warning(f"File {dataset_record_path} does not exist")
            else:
                self.is_resumed = True

            common.print_info(f"Trained models will be save to {self.model_save_path}")

            self.train_episode_list = common.get_episode_directories(self.train_data_path)
            self.eval_episode_list = common.get_episode_directories(self.test_data_path)
        else:
            self.model_save_path = None
            self.train_episode_list = []
            self.eval_episode_list = []

        if self.configs["use_gpu"]:
            if torch.cuda.is_available():
                try:
                    gpu_id = int(self.configs["gpu_id"])
                    torch.cuda.set_device(gpu_id)
                    self.device = torch.device(f"cuda:{gpu_id}")
                    common.print_info(f"Using GPU {gpu_id}")
                except (ValueError, RuntimeError) as e:
                    common.print_error(f"Failed to set device: {e}")
                    exit(-1)
            else:
                common.print_error("Declared to use GPU but that was not available. Use CPU instead")
                self.device = torch.device("cpu")
        else:
            common.print_warning("Chosen to use CPU")
            self.device = torch.device("cpu")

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
        if self._is_training:
            bgr_transforms.insert(1, transforms.ColorJitter(brightness=0.1, hue=0.05))

        depth_transforms = common_transforms

        self.bgr_preprocess = transforms.Compose(bgr_transforms)
        self.depth_preprocess = transforms.Compose(depth_transforms)

        self.network = DiffusionPolicyNetwork(self.configs, self.device, self.run_id, self.is_resumed)

        if self.configs["debug"]:
            self.num_workers = 1
        else:
            self.num_workers = max(1, int(os.cpu_count()))
        common.print_info(f"Using {self.num_workers} workers")

        self.predict_mode = self.configs["predict_mode"]

    def _save_config(self):
        save_path = os.path.join(self.model_save_path, f"{self.run_id}.yaml")
        common.save_omega_config(self.configs, save_path)

    def train(self):
        if self.device.type == "cuda":
            torch.cuda.empty_cache()

        eval_data = self.get_eval_data()
        train_data_loader = self.get_train_data_loader(self.configs["batch_size"])

        self.network.set_lr_scheduler(len(train_data_loader) * self.configs["epochs"])
        self.network.train(train_data_loader, eval_data=eval_data)
        self.network.to_ema()

    def predict(self, obs_deque: collections.deque):
        return self.network.forward(obs_deque)

    def get_train_data_loader(self, batch_size, is_for_eval=False):
        train_data = {"episodes": {"frames": []}, "meta": {"episode_ends": []}}
        common.print_info("Loading training data ...")

        episode_count = 0
        frame_count = 0

        for i, episode_folder_path in enumerate(self.train_episode_list):
            image_memmap_file = osp.join(episode_folder_path, "images.dat")
            image_memmap_meta_file = osp.join(episode_folder_path, "images.meta")
            if osp.exists(image_memmap_file) and osp.exists(image_memmap_meta_file):
                load_image = False
                common.print_info(f"Memmap files for {episode_folder_path} exist, skip loading images")
            else:
                load_image = True
                common.print_info(f"Memmap files for {episode_folder_path} do not exist, will load images")

            data = common.iterate_pkl(episode_folder_path, load_image, skip_frames=self.configs["data_skip_frames"], workers=self.num_workers)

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

        train_dataset = DiffusionPolicyDataset(
            self.configs, data=train_data, bgr_preprocess=self.bgr_preprocess, depth_preprocess=self.depth_preprocess
        )

        dataloader = torch.utils.data.DataLoader(
            train_dataset,
            batch_size=batch_size,
            num_workers=self.num_workers,
            shuffle=not is_for_eval,
            pin_memory=True,
            persistent_workers=True,
        )
        return dataloader

    def get_eval_data(self):
        episode_data = common.iterate_pkl(
            self.eval_episode_list[0], True, self.configs["data_skip_frames"], self.num_workers
        )
        return self.get_stacked_observation_from_episode(episode_data, load_image=True)

    def eval(self, data_path, save_path=None):
        eval_data = self.get_eval_data()
        action, mse, norm_mse = self.network.eval(eval_data)
        print("ACTION_MSE: {}, NORM_MSE: {}".format(mse, norm_mse))
        if save_path is None:
            save_path = "./eval/{}".format(
                data_path.split("/")[-1] + "_" + time.strftime("%m%d_%H%M%S", time.localtime())
            )
        os.makedirs(save_path, exist_ok=True)
        for i in range(len(action)):
            if save_path is not None:
                with open(os.path.join(save_path, str(i) + ".pkl"), "wb") as f:
                    pickle.dump(
                        {
                            "control": action[i],
                            "joint_positions": eval_data[0][i]["joint_positions"],
                        },
                        f,
                    )

    def load(self, ckpt_path):
        if not os.path.exists(ckpt_path):
            raise FileNotFoundError

        self.network.load(ckpt_path)
        common.print_info(f"Model checkpoint {ckpt_path} loaded")

    def save(self, path):
        os.makedirs(path, exist_ok=True)
        model_path = os.path.join(path, "model.ckpt")
        self.network.save(model_path)
        common.print_info("Model saved")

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
                if k not in self.configs["cameras_sequence"]:
                    continue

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

    def _get_image_observation_from_frame(self, frame_data):
        """Rerun a torch.tensor with size of [1, camera_num, image_channel, image_input_height, image_input_width]

        :param frame_data: A dict contains a frame of observation data.
        :return:
        """
        image_list = self._fill_image_tensor_list(frame_data)
        bgr = torch.stack(image_list, dim=0)

        if self.configs["debug"] and self.configs["show_image"]:
            grid_image = data_processing.create_image_grid(bgr)
            data_processing.visualize_image_with_cv2(grid_image)

        return bgr

    def _get_point_cloud_observation_from_frame(self, frame_data):
        point_cloud_list = self._fill_point_cloud_tensor_list(frame_data)
        point_clouds = torch.stack(point_cloud_list, dim=0)
        return point_clouds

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
                ee_poses = [d[key] for d in episode_data]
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
                    normalized_a = data_processing.normalize_array(d[key], self.a_min[:-1], self.a_max[:-1])
                    completeness = d["completeness"]
                    combined = np.append(normalized_a, completeness)
                    combined_actions.append(combined)
                obs_data[key] = np.stack(combined_actions)

        return obs_data

    def get_one_observation_from_frame(self, obs_dict):
        obs_data = {"images": self._get_image_observation_from_frame(obs_dict)}

        if "point_clouds_sequence" in self.configs:
            obs_data["point_clouds"] = self._get_point_cloud_observation_from_frame(obs_dict)

        for k, v in obs_dict.items():
            if k == "joint_positions":
                obs_data["joint_positions"] = np.stack([data_processing.normalize_array(v, self.q_min, self.q_max)])
            elif k == "ee_poses":
                if self.configs["ee_poses_input_size"] in [6, 12]:
                    v = data_processing.standardize_quaternion(v)
                elif self.configs["ee_poses_input_size"] in [9, 18]:
                    pass
                else:
                    common.print_error("The ee_pose length is invalid. Please check.")
                obs_data[k] = np.stack([data_processing.normalize_array(v, self.x_min, self.x_max)])
            elif k == "ee_wrenches":
                obs_data[k] = np.stack([data_processing.normalize_array(v, self.w_min, self.w_max)])

        return obs_data

    def uniform_sampling_torch(self, point_cloud, num_points):
        N, C = point_cloud.shape
        # pad if num_points > N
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
