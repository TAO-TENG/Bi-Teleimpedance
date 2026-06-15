import os
import termcolor
from pathlib import Path
import datetime
from typing import Dict
import numpy as np
import pickle
import cv2

# make new dir
def mk_dir(path_dir):
    if not os.path.isdir(path_dir):
        os.makedirs(path_dir, exist_ok=True)
        return True
    else:
        return False

def count_folders(path):
    """Counts the number of folders under the given path."""
    folder_count = 0
    for root, dirs, files in os.walk(path):
        folder_count += len(dirs)  # Count directories only at current level
        break  # Prevents descending into subdirectories
    return folder_count

def print_color(*args, color=None, attrs=(), **kwargs):
    if len(args) > 0:
        args = tuple(termcolor.colored(arg, color=color, attrs=attrs) for arg in args)
    print(*args, **kwargs)

def save_frame(
    folder: str,
    timestamp: datetime.datetime,
    obs: Dict[str, np.ndarray],
    action: np.ndarray,
    activated=True,
    save_png=False,
) -> None:
    obs["activated"] = {}
    obs["activated"]["l"] = activated
    obs["activated"]["r"] = activated
    obs["control"] = action  # add action to obs

    save_time = timestamp.isoformat().replace(":", "-").replace(".", "-")
    recorded_file = folder + f"{save_time}" + ".pkl"

    with open(recorded_file, "wb") as f:
        pickle.dump(obs, f)

    # save rgb image as png
    if save_png:
        rgb = obs["base_rgb"]
        for i in range(rgb.shape[0]):
            normalized_img = cv2.normalize(rgb[i], None, alpha=0, beta=255, norm_type=cv2.NORM_MINMAX)
            uint_img = normalized_img.astype(np.uint8)
            rgbi = cv2.cvtColor(uint_img, cv2.COLOR_RGB2BGR)
            fn = str(recorded_file)[:-4] + f"-{i}.png"
            cv2.imwrite(fn, rgbi)