import os
import torch
import numpy as np
import os.path as osp
from omegaconf import OmegaConf
import click
import glob
import shutil
from bridger.load_dataset import BridgerDatasetInterface, transfer_nbatch
import bridger.util.util as util
from bridger.util.logger import Logger
from tqdm.auto import tqdm
from bridger.vae_model import VAEModel

from mpl_tools import common

def auto_setup():
    configs = common.load_omega_config("vae")
    run_id = common.get_unique_tag()

    if configs["vae_use_gpu"]:
        if torch.cuda.is_available():
            torch.cuda.set_device("cuda:{}".format(configs["vae_gpu_id"]))
            device = torch.device("cuda")
            common.print_info("Using GPU {}".format(configs["vae_gpu_id"]))
        else:
            common.print_error("Declared to use GPU but that was not available. Use CPU instead")
            device = torch.device("cpu")
    else:
        common.print_warning("Chosen to use CPU")
        device = torch.device("cpu")

    torch.manual_seed(configs["vae_seed"])
    torch.cuda.manual_seed(configs["vae_seed"])
    np.random.seed(configs["vae_seed"])

    dataset = BridgerDatasetInterface("vae", device, None)
    dataloader = dataset.get_train_data_loader(configs["vae_train_params"]["batch_size"])

    return configs, device, dataset, dataloader, run_id,

def set_writer_log(configs, model_save_dir):
    # Set writer and logger
    writer_args = configs["vae_logger_params"]
    writer_args["log_dir"] = model_save_dir
    writer_args["name"] = "logs"
    writer_args["global_rank"] = 0
    writer = util.build_log_writer(writer_args)
    log = Logger(0, writer_args["log_dir"])
    return writer, log

# def save_config(model_save_path, config_name, run_id, configs):
#     save_path = os.path.join(model_save_path, f"{config_name}_{run_id}.yaml")
#     common.save_omega_config(configs, save_path)

# def create_model_save_path(configs, run_id):
#     shared_configs = common.load_omega_config("shared")
#     train_path = osp.join(
#         osp.expanduser(shared_configs["workspace"]),
#         shared_configs["train_dir_name"],
#         f"{run_id}",
#     )
#     model_save_path = osp.join(train_path, shared_configs["ckpt_dir_name"])
#     configs["vae_save_dir"] = model_save_path
#     model_save_dir = os.path.expanduser(model_save_path)
#     if not os.path.exists(model_save_dir):
#         os.makedirs(model_save_dir, exist_ok=False)
#     common.print_info(f"Trained vae models will be save to {model_save_dir}")
#     return configs, model_save_dir

def main():
    configs, device, dataset, dataloader, run_id = auto_setup()

    model = VAEModel(configs, device, run_id)

    writer, log = set_writer_log(configs, os.path.expanduser(model.model_save_path))

    optimizer, sched = util.build_optimizer_sched(configs["vae_train_params"], model.net_module_dict, log)
    model.net_module_dict.train()

    for it in tqdm(range(configs["vae_train_params"]["num_itr"]), desc="Epoch", unit="item"):
        with tqdm(dataloader, desc="Batch", leave=False) as epoch_data:
            for nbatch in epoch_data:
                nbatch_new = transfer_nbatch(nbatch, model, device, has_grad=True)
                loss, loss_info = model.get_loss(nbatch_new, device)
                loss.backward()
                optimizer.step()
                optimizer.zero_grad()
                model.ema.step(model.net_module_dict)
                epoch_data.set_postfix(loss= "{:+.5f}".format(loss_info["loss"].item()))
            if sched is not None:
                sched.step()

            if it % configs["vae_log_freq"] == 0:
                model.log_info(writer, log, loss_info, optimizer, it, configs["vae_train_params"]["num_itr"])

            if it % configs["vae_save_freq"] == 0 and it != 0:
                model.save_model(ckpt_path=os.path.expanduser(model.model_save_path), itr=it)
                torch.save(
                    {
                        "optimizer": optimizer.state_dict(),
                        "sched": sched.state_dict() if sched is not None else sched,
                    },
                    os.path.join(os.path.expanduser(model.model_save_path), "optimizer.pt"),
                )
    writer.close()

if __name__ == "__main__":
    main()
