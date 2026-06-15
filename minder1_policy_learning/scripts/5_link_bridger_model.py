#!/usr/bin/env python3
import os
import click
import os.path as osp
from mpl_tools import common
import glob

@click.command()
@click.option("-e", "--epoch", type=int, default=0, help="The epoch model to use. 0 is for the last one")
def main(epoch):
    shared_configs = common.load_omega_config("shared")
    train_dir_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["train_dir_name"])

    if epoch == 0:
        ckpt_name = "bridger_model.pt"
    else:
        ckpt_name = f"bridger_model_{epoch}.pt"

    selected_trainings = []
    for training in os.listdir(train_dir_path):
        ckpt_path = osp.join(train_dir_path, training, shared_configs["ckpt_dir_name"])
        ckpt_list = glob.glob(osp.join(ckpt_path, ckpt_name))

        if len(ckpt_list) != 1:
            common.print_warning(f"{ckpt_path} is ignored because it does not contain {ckpt_name}")
            continue

        if common.expect_yes_no_input(f"Should {training} be added for inference"):
            selected_trainings.append(training)

    if not selected_trainings:
        common.print_warning("No training was selected")
        exit(0)

    inference_model_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["model_dir_name"])
    if not osp.exists(inference_model_path):
        os.makedirs(inference_model_path)

    for training in selected_trainings:
        source_path = osp.join(train_dir_path, training)
        target_link_path = osp.join(inference_model_path, training)

        os.symlink(source_path, target_link_path)
        common.print_info(f"Created link from {source_path} to {target_link_path}")
if __name__ == "__main__":
    main()
