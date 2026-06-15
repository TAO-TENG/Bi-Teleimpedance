import pickle
import os

import numpy as np
import torch

import mpl_tools.data_processing as data_processing


class DiffusionPolicyDataset(torch.utils.data.Dataset):
    def __init__(
        self,
        configs,
        data: dict,
        bgr_preprocess,
        depth_preprocess,
    ):
        self.configs = configs

        self.data = data
        self.bgr_preprocess = bgr_preprocess
        self.depth_preprocess = depth_preprocess

        episode_ends = data["meta"]["episode_ends"]
        self.indices = self.create_sample_indices(episode_ends)

        if self.configs["debug"]:
            self.num_workers = 1
        else:
            self.num_workers = max(1, int(os.cpu_count()))

    def __len__(self):
        return len(self.indices)

    def _fill_image_tensor_list(self, frame_data):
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

    def _get_image_observations_from_paths(self, pkl_paths):
        """
        Rerun a torch.tensor with size of [len(pkl_paths), camera_num, image_channel, image_h/2, image_w/2]

        :param pkl_paths:
        :return:
        """
        import concurrent

        stacked_image_tensor = torch.zeros(
            (
                len(pkl_paths),
                len(self.configs["cameras_sequence"]),
                3,
                self.configs["image_input_height"],
                self.configs["image_input_width"],
            ),
            dtype=torch.float32,
        )

        def process_bgr(path):
            with open(path, "rb") as f:
                data = pickle.load(f)
                image_list = self._fill_image_tensor_list(data)
                bgr = torch.stack(image_list, dim=0)

                if self.configs["debug"] and self.configs["show_image"]:
                    grid_image = data_processing.create_image_grid(bgr)
                    data_processing.visualize_image_with_cv2(grid_image, "After processing")

                return bgr

        with concurrent.futures.ThreadPoolExecutor(max_workers=self.num_workers) as executor:
            future_to_data = {executor.submit(process_bgr, path): (path, i) for i, path in enumerate(pkl_paths)}
            for future in concurrent.futures.as_completed(future_to_data):
                d, i = future_to_data[future]
                stacked_image_tensor[i] = future.result()

        return stacked_image_tensor

    def sample_sequence(
        self,
        episode_idx,
        buffer_start_idx,
        buffer_end_idx,
    ):
        """Samples a sequence of data from the specified episode and buffer indices.

        This function extracts a sequence of frames from the dataset based on the provided
        episode index and buffer start/end indices. It constructs a result dictionary containing
        various observations such as control inputs, joint positions, end-effector poses,
        end-effector wrenches, file paths for images, and image tensors. For observations that
        require a historical horizon (e.g., joint_positions, ee_poses, ee_wrenches), if the
        required history goes beyond the start of the episode, it pads the sequence with the
        initial observation to maintain the desired observation horizon length.

        Args:
            episode_idx (int): The index of the episode from which to sample the sequence.
            buffer_start_idx (int): The starting index within the episode's buffer.
            buffer_end_idx (int): The ending index within the episode's buffer.

        Returns:
            dict: A dictionary containing sampled data with keys corresponding to different
                  types of observations ('control', 'joint_positions', 'ee_poses', 'ee_wrenches',
                  'file_path', 'images') and values as torch tensors or lists of data.
        """
        result = dict()

        buffer_indices = np.linspace(buffer_start_idx + 1, buffer_end_idx, self.configs["predict_horizon"], dtype=int)
        if self.configs["predict_mode"] == "include_prior_actions":
            prior_action_horizon = self.configs["traj_inpainting_params"]["prior_action_horizon"]
            for k, v in self.data["episodes"]["frames"][episode_idx].items():
                if k == "control":
                    result[k] = torch.tensor(v[buffer_indices], dtype=torch.float32)
                else:
                    obs_start_idx = prior_action_horizon - self.configs["traj_inpainting_params"]["obs_horizon"]
                    obs_end_idx = prior_action_horizon
                    assert obs_start_idx >= 0, "The observation horizon must be smaller that the prior action horizon"
                    obs_indices = buffer_indices[obs_start_idx:obs_end_idx]
                    if k == "joint_positions" or k == "ee_poses" or k == "ee_wrenches":
                        result[k] = torch.tensor(v[obs_indices], dtype=torch.float32)
                        result[k] += torch.randn_like(result[k]) * self.configs["state_noise"]
                        # assert result[k].size(0) == self.configs["obs_horizon"]
                    elif k == "file_path":
                        pkl_paths = v[obs_indices]
                        result["images"] = self._get_image_observations_from_paths(pkl_paths)
                        # assert result["images"].size(0) == self.configs["obs_horizon"]
                    elif k == "image_memmap_meta":
                        file_path = v["file_path"]
                        shape = v["shape"]
                        memmap_array = np.memmap(file_path, dtype=np.float32, mode="r", shape=shape)
                        result["images"] = torch.tensor(memmap_array[obs_indices],
                                                            dtype=torch.float32)
                    elif k == "images" or k == "point_clouds":
                        result[k] = v[obs_indices]
        elif self.configs["predict_mode"] == "classic":
            for k, v in self.data["episodes"]["frames"][episode_idx].items():
                if k == "control":
                    result[k] = torch.tensor(v[buffer_indices], dtype=torch.float32)
                else:
                    obs_start_idx = buffer_start_idx + 1 - self.configs["obs_horizon"]
                    obs_end_idx = buffer_start_idx + 1

                if k == "joint_positions" or k == "ee_poses" or k == "ee_wrenches":
                    if obs_start_idx < 0:
                        starting_obs = np.tile(v[0], (-obs_start_idx, 1))
                        result[k] = torch.tensor(np.vstack((starting_obs, v[:obs_end_idx])), dtype=torch.float32)
                    else:
                        result[k] = torch.tensor(v[obs_start_idx:obs_end_idx], dtype=torch.float32)
                    result[k] += torch.randn_like(result[k]) * self.configs["state_noise"]
                    # assert result[k].size(0) == self.configs["obs_horizon"]
                elif k == "image_memmap_meta":
                    file_path = v["file_path"]
                    shape = v["shape"]
                    memmap_array = np.memmap(file_path, dtype=np.float32, mode="r", shape=shape)

                    if obs_start_idx < 0:
                        starting_obs = torch.tile(
                            torch.tensor(memmap_array[0], dtype=torch.float32), (-obs_start_idx, 1)
                        ).unsqueeze(dim=0)
                        result["images"] = torch.vstack(
                            (starting_obs, torch.tensor(memmap_array[:obs_end_idx], dtype=torch.float32))
                        )
                    else:
                        result["images"] = torch.tensor(memmap_array[obs_start_idx:obs_end_idx], dtype=torch.float32)
                elif k == "images" or k == "point_clouds":
                    if obs_start_idx < 0:
                        starting_obs = torch.tile(v[0], (-obs_start_idx, 1, 1, 1, 1))
                        result[k] = torch.vstack((starting_obs, v[:obs_end_idx]))
                    else:
                        result[k] = v[obs_start_idx:obs_end_idx]
        else:
            raise ValueError("The predict mode must either be classic or include_prior_actions!")
        return result

    def create_sample_indices(
        self,
        episode_ends: np.ndarray,
    ):
        """

        :param episode_ends:
        :return: [[episode_idx, buffer_start_idx, buffer_end_idx], ...]
        """
        indices = list()
        if self.configs["predict_mode"] == "classic":
            predict_horizon = self.configs["predict_horizon"]
        elif self.configs["predict_mode"] == "include_prior_actions":
            predict_horizon = self.configs["traj_inpainting_params"]["predict_horizon"]
        else:
            raise ValueError("The predict mode must either be classic or include_prior_actions!")

        for episode_idx, episode_end_idx in enumerate(episode_ends):
            episode_start_idx = 0 if episode_idx == 0 else episode_ends[episode_idx - 1]
            episode_length = episode_end_idx - episode_start_idx

            for idx in range(episode_length - predict_horizon - 1):
                buffer_start_idx = idx
                buffer_end_idx = (
                    idx
                    # + self.configs["data_skip_frames"] * (predict_horizon - 1)
                    + predict_horizon
                )
                if buffer_end_idx >= episode_length:
                    continue
                indices.append([episode_idx, buffer_start_idx, buffer_end_idx])
        indices = np.array(indices)
        return indices

    def __getitem__(self, index):
        return self.sample_sequence(*self.indices[index])
