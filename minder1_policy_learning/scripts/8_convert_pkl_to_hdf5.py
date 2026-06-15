#!/usr/bin/env python3
import os

import rclpy
import glob
import pickle
import click
import h5py
import json

from pathlib import Path
import os.path as osp

from rclpy.node import Node

from mpl_tools import common


class PKLConverter(Node):
    def __init__(self, full_work_path):
        super().__init__("pkl_converter")

        self.configs = common.load_omega_config("shared")

        pkl_path = osp.join(full_work_path, "pkl")
        if not osp.exists(pkl_path):
            raise FileNotFoundError

        self.episode_folders = sorted(self.get_subfolder_paths(pkl_path))

        common.print_info(f"Found the following {len(self.episode_folders)} pkl folders in {pkl_path}:")
        for f in self.episode_folders:
            common.print_info(f)

        self.hdf5_output_path = osp.join(full_work_path, "rdt_data")

        if not osp.exists(self.hdf5_output_path):
            os.makedirs(self.hdf5_output_path, exist_ok=True)

        common.save_omega_config(self.configs, osp.join(self.hdf5_output_path, "shared.yaml"))

    @staticmethod
    def get_subfolder_paths(directory):
        path = Path(directory)
        subfolders = [str(p) for p in path.rglob("*/") if p.is_dir()]
        return subfolders

    def process(self):
        file_num = len(self.episode_folders)

        for i, folder in enumerate(self.episode_folders, start=1):
            common.print_info(f"--- Episode {i}/{file_num} ---")
            pkl_files = sorted(glob.glob(osp.join(folder, "*.pkl")))

            if not pkl_files:
                common.print_error(f"Folder {folder} contains no pkl file")
                continue

            episode_data = dict()
            for j, pkl in enumerate(pkl_files, start=1):
                common.print_info_in_place(f"Start processing {j}/{len(pkl_files)} frames")
                with open(pkl, "rb") as f:
                    data = pickle.load(f)

                if not episode_data:
                    for k, v in data.items():
                        episode_data[k] = [v]
                else:
                    for k, v in data.items():
                        episode_data[k].append(v)

            self.save_to_hdf5(folder, episode_data)
            self.create_instructions(folder)

    def save_to_hdf5(self, folder, episode_data):
        folder_name = osp.basename(folder)
        save_folder = osp.join(self.hdf5_output_path, f"{folder_name}")
        os.makedirs(save_folder, exist_ok=True)

        save_path = osp.join(save_folder, f"{folder_name}.hdf5")
        with h5py.File(save_path, "w") as f:
            for k, v in episode_data.items():
                try:
                    f.create_dataset(k, data=v)
                except Exception as e:
                    common.print_error(f"Failed to create dataset for key {k}: {e}")

    def create_instructions(self, folder):
        instruction = "Left arm pickup a cup and put it on the bottom right corner of the rack"
        instruction_dict = {
            "instruction": instruction,
            "simplified_instruction": [instruction],
            "expanded_instruction": [instruction],
        }

        folder_name = osp.basename(folder)
        save_folder = osp.join(self.hdf5_output_path, f"{folder_name}")
        file_path = osp.join(save_folder, "expanded_instruction_gpt-4-turbo.json")

        with open(file_path, "w", encoding="utf-8") as f:
            json.dump(instruction_dict, f, ensure_ascii=False, indent=4)


@click.command()
@click.argument("work_dir", type=str)
def main(work_dir):
    rclpy.init()
    full_work_path = osp.join(os.environ.get("HOME"), work_dir)

    node = PKLConverter(full_work_path)

    node.process()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
