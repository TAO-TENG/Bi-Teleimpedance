import os
import torch
import numpy as np
import os.path as osp
from omegaconf import OmegaConf
import glob
from bridger.load_dataset import BridgerDatasetInterface, transfer_nbatch
from bridger.stochastic_interpolants import StochasticInterpolants
import bridger.util.util as util
from bridger.util.logger import Logger
from tqdm.auto import tqdm
from mpl_tools import common
import click

def auto_setup(config_name, prior_id, train_id, gpu_id):
    configs = common.load_omega_config(config_name)
    run_id = f"{configs['model_class']}_" + common.get_unique_tag()

    if gpu_id >= 0:
        configs["gpu_id"] = gpu_id
        common.print_info(f"Specifically set gpu_id as {configs['gpu_id']}")

    if configs["bridger_use_gpu"]:
        if torch.cuda.is_available():
            torch.cuda.set_device("cuda:{}".format(configs["bridger_gpu"]))
            device = torch.device("cuda")
            common.print_info("Using GPU {}".format(configs["bridger_gpu"]))
        else:
            common.print_error("Declared to use GPU but that was not available. Use CPU instead")
            device = torch.device("cpu")
    else:
        common.print_warning("Chosen to use CPU")
        device = torch.device("cpu")

    torch.manual_seed(configs["bridger_seed"])
    torch.cuda.manual_seed(configs["bridger_seed"])
    np.random.seed(configs["bridger_seed"])

    if train_id >= 0:
        configs["train_id"] = train_id
        common.print_info(f"Specifically set train_id as {configs['train_id']}")

    dataset = BridgerDatasetInterface(model_name="bridger", device=device, prior_id=prior_id, train_id=train_id, config=configs)
    dataloader = dataset.get_train_data_loader(configs["bridger_train_params"]["batch_size"])

    prior_config = get_prior_configs(prior_id)
    prior_model_type = prior_config["model_class"]
    merged_config = OmegaConf.merge(configs, prior_config)
    merged_config["train_id"] = train_id
    merged_config["model_class"] = config_name
    merged_config["prior_id"] = prior_id
    merged_config["prior_model_type"] = prior_model_type

    # if os.path.islink(osp.join(osp.join(os.environ.get("HOME"), "openmind_model"), configs["model_dir_name"])):
    #     original_path = os.readlink(
    #         osp.join(osp.join(os.environ.get("HOME"), "openmind_model"), configs["model_dir_name"]))
    #     assert configs["prior_model_type"] in ["dp", "vae"],common.print_error("prior_model_type must be either dp or vae")
    #     if configs["prior_model_type"] == "dp":
    #         prior_ckpt_path = osp.join(original_path, "last.ckpt")
    #     elif configs["prior_model_type"] == "vae":
    #         prior_ckpt_path = osp.join(original_path, "model.pt")
    # else:
    #     prior_ckpt_path = osp.join(
    #         osp.join(os.environ.get("HOME"), "openmind_model"), configs["model_dir_name"], "last.ckpt")

    return device, dataset, dataloader, run_id, merged_config

def save_config(model_save_path, config_name, run_id, configs):
    save_path = os.path.join(model_save_path, f"{config_name}_{run_id}.yaml")
    common.save_omega_config(configs, save_path)

def create_model_save_path(configs, run_id):
    shared_configs = common.load_omega_config("shared")
    model_save_dir = os.path.join(shared_configs["train_work_dir"], "bridger_model", f"{run_id}")
    configs["bridger_save_dir"] = model_save_dir
    model_save_dir = os.path.expanduser(model_save_dir)
    if not os.path.exists(model_save_dir):
        os.makedirs(model_save_dir, exist_ok=False)
    common.print_info(f"Trained bridger models will be save to {model_save_dir}")
    return configs, model_save_dir

def get_prior_configs(prior_id):
    shared_configs = common.load_omega_config("shared")
    train_ws = osp.join(osp.expanduser(shared_configs["workspace"]), "train")
    train_folders = os.listdir(train_ws)
    if prior_id not in train_folders:
        common.print_warning(
            f"Given prior model folder '{prior_id}' is not in known train folders:\n {train_folders}")
        exit(-1)
    ckpt_load_path = osp.join(train_ws, prior_id, shared_configs["ckpt_dir_name"])
    config_load_path = glob.glob(osp.join(ckpt_load_path, "*.yaml"))
    assert len(config_load_path) == 1, common.print_error(
        f"There should be only 1 config file in {ckpt_load_path}")
    config_load_path = config_load_path[0]
    common.print_info(f"Found config {config_load_path} of which serves as source distribution")
    prior_config = common.load_omega_config(config_load_path)
    return prior_config

def set_writer_log(configs, model_save_dir):
    # Set writer and logger
    writer_args = configs["bridger_logger_params"]
    writer_args["log_dir"] = model_save_dir
    writer_args["name"] = "logs"
    writer_args["global_rank"] = 0
    writer = util.build_log_writer(writer_args)
    log = Logger(0, writer_args["log_dir"])
    return writer, log

@click.command()
@click.argument("config_name", type=str)
@click.argument("prior_id", type=str)
@click.option("--train_id", "-i", type=int, default=-1, help="ID of this training. -1 means using the default.")
@click.option("--gpu_id", "-g", type=int, default=-1, help="ID of the GPU used. -1 means using the default.")
def main(config_name, prior_id, train_id, gpu_id):
    (device, dataset, dataloader, run_id, merged_config) = auto_setup(config_name, prior_id, train_id, gpu_id)

    model = StochasticInterpolants(configs=merged_config, device=device, run_id=run_id)
    model.load_model(prior_id)
    model.load_prior_model()

    writer, log = set_writer_log(merged_config, os.path.expanduser(model.model_save_path))

    if not merged_config["freeze_encoders"]:
        model.net_module_dict.train()
        model.ema_net_module_dict.train()
        optimizer, sched = util.build_optimizer_sched(merged_config["bridger_train_params"], model.net_module_dict, log)
    else:
        model.net_module_dict["sde_net"].train()
        model.ema_net_module_dict["sde_net"].train()
        optimizer, sched = util.build_optimizer_sched(merged_config["bridger_train_params"], model.net_module_dict["sde_net"], log)

    for it in tqdm(range(merged_config["bridger_train_params"]["num_itr"]), desc="Epoch", unit="item"):
        with tqdm(dataloader, desc="Batch", leave=False) as epoch_data:
            for nbatch in epoch_data:
                if not merged_config["use_bridger_encoders"] and merged_config["freeze_encoders"]:
                    nbatch_new = transfer_nbatch(nbatch, model, device, has_grad=False)
                    loss, loss_info = model.get_loss(nbatch_new, nbatch_new, device)
                else:
                    nbatch_new = transfer_nbatch(nbatch, model, device, has_grad=True)
                    nbatch_prior = transfer_nbatch(nbatch, model.prior_model, device, has_grad=False)
                    loss, loss_info = model.get_loss(nbatch_new, nbatch_prior, device)
                loss.backward()
                optimizer.step()
                optimizer.zero_grad()
                if merged_config["freeze_encoders"]:
                    model.ema.step(model.net_module_dict["sde_net"])
                else:
                    model.ema.step(model.net_module_dict)
                epoch_data.set_postfix(v_loss= "{:+.5f}".format(loss_info["v_loss"].item()),
                                       s_loss = "{:+.5f}".format(loss_info["s_loss"].item()))
            if sched is not None:
                sched.step()

            if (it) % merged_config["bridger_log_freq"] == 0:
                model.log_info(writer, log, loss_info, optimizer, it, merged_config["bridger_train_params"]["num_itr"])

            if (it) % merged_config["bridger_save_freq"] == 0 and it != 0:
                model.save_model(ckpt_path=osp.expanduser(model.model_save_path), itr=it)
                torch.save(
                    {
                        "optimizer": optimizer.state_dict(),
                        "sched": sched.state_dict() if sched is not None else sched,
                    },
                    os.path.join(osp.expanduser(model.model_save_path), "optimizer.pt"),
                )
    writer.close()

if __name__ == "__main__":
    main()
