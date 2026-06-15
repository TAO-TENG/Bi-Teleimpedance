#!/usr/bin/env python3
import os
import os.path as osp
import click
import glob

from dp.policy_interface import PolicyInterface
from mpl_tools import common


@click.command()
@click.argument("config_name", type=str)
@click.option("--resume", "-r", type=str, help="The working folder name to resume from.")
@click.option("--train_id", "-i", type=int, default=-1, help="ID of this training. -1 means using the default.")
@click.option("--gpu_id", "-g", type=int, default=-1, help="ID of the GPU used. -1 means using the default.")
def main(config_name, resume, train_id, gpu_id):
    if resume:
        shared_configs = common.load_omega_config("shared")
        train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
        train_folders = os.listdir(train_ws)
        if resume not in train_folders:
            common.print_warning(f"Given resume folder '{resume}' is not in known train folders:\n {train_folders}")
            exit(-1)

        ckpt_load_path = osp.join(train_ws, resume, shared_configs["ckpt_dir_name"], "last.ckpt")
        config_load_path = glob.glob(osp.join(osp.dirname(ckpt_load_path), "*.yaml"))

        assert len(config_load_path) == 1, common.print_error(f"There should be only 1 config file in {ckpt_load_path}")
        config_load_path = config_load_path[0]
        common.print_info(f"Found config {config_load_path} to resume from")

        if not osp.exists(ckpt_load_path):
            common.print_warning(f"Tried to resume from last training but the ckpt {ckpt_load_path} does not exist")
            exit(-1)
        common.print_info(f"Found checkpoint {ckpt_load_path} to resume from")

        model_configs = common.load_omega_config(config_load_path)

        if gpu_id >= 0:
            model_configs["gpu_id"] = gpu_id
            common.print_info(f"Specifically set gpu_id as {model_configs['gpu_id']}")

        trainer = PolicyInterface(model_configs, resume)
        trainer.load(ckpt_load_path)
        common.print_info(f"🚀 Resume training {config_name} from {resume}")
    else:
        # Try to grab the yaml config from the data path
        shared_configs = common.load_omega_config("shared")
        data_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["data_dir_name"])
        config_load_path = glob.glob(osp.join(data_path, f"{config_name}_train_{train_id}", "*.yaml"))

        model_configs = common.load_omega_config(config_load_path[0])

        if train_id >= 0:
            model_configs["train_id"] = train_id
            common.print_info(f"Specifically set train_id as {model_configs['train_id']}")

        if gpu_id >= 0:
            model_configs["gpu_id"] = gpu_id
            common.print_info(f"Specifically set gpu_id as {model_configs['gpu_id']}")

        run_id = f"{model_configs['model_class']}_" + common.get_unique_tag()
        model_configs["model_id"] = run_id
        trainer = PolicyInterface(model_configs, run_id)
        common.print_info(f"🚀 Start training {config_name} from scratch")

    trainer.train()


if __name__ == "__main__":
    main()
