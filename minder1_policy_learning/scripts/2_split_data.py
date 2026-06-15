import os.path as osp
import click
import os
import glob

from mpl_tools import common


class DataSplitter:
    def __init__(self, pkl_work_paths, train_id, config_name):
        """

        :param pkl_work_paths: Path like string containing the `pkl` folder.
        """
        self.shared_configs = common.load_omega_config("shared")
        self.model_configs = common.load_omega_config(config_name)

        if train_id >= 0:
            self.train_id = train_id
            common.print_info(f"Specifically set train_id as {self.train_id}")
        else:
            self.train_id = 0 if "train_id" not in self.model_configs else self.model_configs["train_id"]
            common.print_info(f"Using default train_id set in config: {self.train_id}")

        for p in pkl_work_paths:
            if not osp.exists(p):
                raise FileNotFoundError(f"PKL work path {p} does not exist")

        self.pkl_work_paths = pkl_work_paths

        self.dataset_root_path = osp.join(
            osp.expanduser(self.shared_configs["workspace"]), self.shared_configs["data_dir_name"]
        )
        if not osp.exists(self.dataset_root_path):
            os.makedirs(self.dataset_root_path)

        self._save_pkl_work_paths()

        self.train_path = osp.join(self.dataset_root_path, f"{self.model_configs['model_class']}_train_{self.train_id}")
        if not osp.exists(self.train_path):
            os.makedirs(self.train_path)
        else:
            if not common.expect_yes_no_input(f"Train path {self.train_path} already exist, overwrite?"):
                exit(-1)

        self.test_path = osp.join(self.dataset_root_path, f"{self.model_configs['model_class']}_test_{self.train_id}")
        if not osp.exists(self.test_path):
            os.makedirs(self.test_path)

        self._remove_symlink_under_path(self.train_path)
        self._remove_symlink_under_path(self.test_path)

    def _save_pkl_work_paths(self):
        record_path = osp.join(
            self.dataset_root_path, self.shared_configs["dataset_record_file"] + f"_{self.train_id}.md"
        )
        with open(record_path, "w") as f:
            for p in self.pkl_work_paths:
                dataset_name = p.split("/")[-2]
                f.write(dataset_name)
            f.write("\nmodel type: " + self.model_configs["model_class"])

    @staticmethod
    def _remove_symlink_under_path(path):
        sub_dirs = sorted(glob.glob(osp.join(path, "*")))
        if not sub_dirs:
            return

        for sub_dir in sub_dirs:
            if osp.islink(sub_dir):
                os.unlink(sub_dir)
        common.print_info(f"Removed existing links under {path}")

    def process(self):
        all_sub_dir_paths = []
        for p in self.pkl_work_paths:
            for dir_name in sorted(os.listdir(p)):
                sub_dir_path = os.path.join(p, dir_name)
                # if osp.isdir(sub_dir_path):
                all_sub_dir_paths.append(sub_dir_path)

        train_dir_paths = all_sub_dir_paths[:-1]
        test_dir_paths = all_sub_dir_paths[-1:]

        train_episode_counts = self._make_symlinks(train_dir_paths, True)
        test_episode_counts = self._make_symlinks(test_dir_paths, False)
        common.print_info(f"{train_episode_counts} for training, {test_episode_counts} for testing")

    def _make_symlinks(self, dir_paths, is_train_data):
        count = 0
        for src_path in dir_paths:
            name = osp.basename(src_path)
            if is_train_data:
                tgt_path = osp.join(self.train_path, name)
            else:
                tgt_path = osp.join(self.test_path, name)
            os.symlink(src_path, tgt_path)
            count += 1
            if is_train_data:
                common.print_info(f"Linked {src_path} to {tgt_path} for training")
            else:
                common.print_info(f"Linked {src_path} to {tgt_path} for testing")
        return count


@click.command()
@click.argument("pkl_dir", type=str, nargs=-1)
@click.option("--train_id", "-i", type=int, default=-1, help="ID of this training. -1 means using the default.")
@click.option(
    "--config_name", "-c", default="dp_dual", type=str, help="Model specific config file's name."
)
def main(pkl_dir, train_id, config_name):
    print("++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++")
    print(
        "The program will create two symlinks: train and test under ~/openmind_ws/data.\n "
        "Both link to ~/pkl_dir/pkl. It also support multiple pkl_dirs"
    )
    print("++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++++")

    pkl_work_paths = []
    for d in pkl_dir:
        pkl_work_path = osp.join(os.environ.get("HOME"), d, "pkl")
        pkl_work_paths.append(pkl_work_path)

    node = DataSplitter(pkl_work_paths, train_id, config_name)
    node.process()


if __name__ == "__main__":
    main()
