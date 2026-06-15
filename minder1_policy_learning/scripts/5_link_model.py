#!/usr/bin/env python3
import glob
import os
import click
import os.path as osp

from mpl_tools import common


@click.command()
@click.option("-e", "--epoch", type=int, default=0, help="The epoch model to use. 0 is for the last one")
def main(epoch):
    shared_configs = common.load_omega_config("shared")
    train_dir_path = str(osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["train_dir_name"]))

    if epoch == 0:
        ckpt_name = ["last.ckpt", "bridger_model.pt"]
    else:
        ckpt_name = [f"model_epoch_{epoch}.ckpt", f"bridger_model_{epoch}.pt"]

    selected_trainings = []
    unselected_trainings = []
    for training in os.listdir(train_dir_path):
        train_path = osp.join(train_dir_path, training)
        if osp.isfile(train_path):
            continue

        ckpt_path = osp.join(train_path, shared_configs["ckpt_dir_name"])
        ckpt_list = glob.glob(osp.join(ckpt_path, ckpt_name[0]))
        bridger_ckpt_list = glob.glob(osp.join(ckpt_path, ckpt_name[1]))

        if len(ckpt_list) != 1 and len(bridger_ckpt_list) != 1:
            common.print_warning(f"{ckpt_path} is ignored because it does not contain {ckpt_name[0]} or {ckpt_name[1]}")
            continue

        record = glob.glob(osp.join(train_dir_path, training, shared_configs["dataset_record_file"] + "*.md"))[0]
        if osp.isfile(record):
            with open(record, "r") as f:
                dataset_name = f.readline().strip()
        else:
            dataset_name = ""

        if common.expect_yes_no_input(f"Should {training} ({dataset_name}) be added for inference"):
            selected_trainings.append(training)
        else:
            unselected_trainings.append(training)

    if not selected_trainings:
        common.print_warning("No training was selected")
        exit(0)

    inference_model_path = osp.join(osp.expanduser(shared_configs["workspace"]), shared_configs["model_dir_name"])
    if not osp.exists(inference_model_path):
        os.makedirs(inference_model_path)

    for training in selected_trainings:
        source_path = osp.join(train_dir_path, training)
        target_link_path = osp.join(inference_model_path, training)

        if osp.islink(target_link_path):
            common.print_info(f"{source_path} already linked to {target_link_path}")
            continue

        os.symlink(source_path, target_link_path)
        common.print_info(f"Created link from {source_path} to {target_link_path}")

    for training in unselected_trainings:
        target_link_path = osp.join(inference_model_path, training)

        if osp.islink(target_link_path):
            os.unlink(target_link_path)
            common.print_info(f"Removed link {target_link_path}")


if __name__ == "__main__":
    main()
