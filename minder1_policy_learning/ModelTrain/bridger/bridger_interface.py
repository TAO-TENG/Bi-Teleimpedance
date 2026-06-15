import os
import numpy as np
import torch
from torchvision import transforms
from mpl_tools import common
import mpl_tools.data_processing as data_processing


__all__ = ["BridgerPolicyInterface"]


class BridgerPolicyInterface:
    def __init__(self, config_name):
        """
        :param config_name: OmegaConfig's YAML config file name without .yaml or a full path to the config file
        """
        self.configs = common.load_omega_config(config_name)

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

        if "point_clouds_sequence" in self.configs:
            self.num_points = self.configs["point_cloud"]["num_points"]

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
        depth_transforms = common_transforms

        self.bgr_preprocess = transforms.Compose(bgr_transforms)
        self.depth_preprocess = transforms.Compose(depth_transforms)

        if self.configs["debug"]:
            self.num_workers = 1
        else:
            self.num_workers = max(1, int(os.cpu_count()))
        common.print_info(f"Using {self.num_workers} workers")

    # def _fill_image_list(self, frame_data):
    #     image_list = []
    #     camera_index = 0
    #     for k, v in frame_data.items():
    #         if "camera" in k:
    #             # Make sure the order is kept. The camera keys should be like 'camera_1, camera_2 ...'
    #             current_index = k.split("_")[-1]
    #             assert int(current_index) > camera_index
    #             camera_index = int(current_index)
    #
    #             if len(v.shape) == 2:
    #                 v = np.stack([v] * 3, axis=-1).astype(np.float32)
    #                 v = v / self.configs["depth_limit"] * 255.0
    #                 if self.configs["debug"] and self.configs["show_image"]:
    #                     data_processing.visualize_image_with_cv2(v)
    #             image_list.append(v)
    #
    #     assert len(image_list) == len(self.configs["cameras_sequence"])
    #     return image_list

    # def _get_bgr_image_from_frame(self, frame_data):
    #     """Rerun a torch.tensor with size of [1, camera_num, image_channel, image_input_height, image_input_width]
    #
    #     :param frame_data: A dict contains a frame of observation data.
    #     :return:
    #     """
    #     image_list = self._fill_image_list(frame_data)
    #
    #     image_size = image_list[0].shape
    #     image_h, image_w = image_size[0], image_size[1]
    #
    #     bgr = np.concatenate([np.expand_dims(image, 0) for image in image_list], axis=0).reshape(
    #         -1, image_h, image_w, 3
    #     )
    #
    #     if self.configs["debug"] and self.configs["show_image"]:
    #         data_processing.visualize_image_with_cv2(bgr[-1])
    #
    #     # [camera_num, h, w, c] -> [camera_num, c, h, w]
    #     bgr = bgr.transpose(0, 3, 1, 2).astype(np.float32)
    #     bgr = self.downsample(torch.tensor(bgr))
    #     bgr = self.bgr_normalization_transform(bgr)
    #     if self.configs["debug"] and self.configs["show_image"]:
    #         data_processing.visualize_image_with_cv2(bgr[-1])
    #     return bgr

    # def get_observation_from_dict(self, obs_dict):
    #     obs_data = {"images": self._get_bgr_image_from_frame(obs_dict)}
    #
    #     for k, v in obs_dict.items():
    #         if k == "joint_positions":
    #             obs_data["joint_positions"] = np.stack([data_processing.normalize_array(v, self.q_min, self.q_max)])
    #         elif k == "ee_poses":
    #             obs_data[k] = np.stack([data_processing.normalize_array(v, self.x_min, self.x_max)])
    #         elif k == "ee_wrenches":
    #             obs_data[k] = np.stack([data_processing.normalize_array(v, self.w_min, self.w_max)])
    #
    #     return obs_data

    def get_unnormalized_action(self, action):
        """
        :param action: normalized action(pred_horizon, action_dim)
        :return unnormalized_action: unnormalized action(action_horizon, action_dim)
        """

        unnormalized_action = data_processing.undo_normalize_array(action, self.a_min, self.a_max)

        # only take action_horizon number of actions
        end = self.configs["action_horizon"]
        return unnormalized_action[:end, :]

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

    def get_one_observation_from_frame(self, obs_dict):
        obs_data = {"images": self._get_image_observation_from_frame(obs_dict)}

        if "point_clouds_sequence" in self.configs:
            obs_data["point_clouds"] = self._get_point_cloud_observation_from_frame(obs_dict)

        for k, v in obs_dict.items():
            if k == "joint_positions":
                obs_data["joint_positions"] = np.stack([data_processing.normalize_array(v, self.q_min, self.q_max)])
            elif k == "ee_poses":
                v = data_processing.standardize_quaternion(v)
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