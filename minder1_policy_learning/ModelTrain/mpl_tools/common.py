import os
import re

import socket
import time
import random
import string
import yaml
import psutil
import difflib
import subprocess

import cv2 as cv
import numpy as np
import os.path as osp

from functools import wraps
from omegaconf import OmegaConf
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion

import wandb


def _preprocess_print(*args):
    """Preprocess the input for colorful printing.

    Args:
        args (Any|None): One or more any type arguments to print.

    Returns:
        str Msg to print.
    """
    str_args = ""
    for a in args:
        if isinstance(a, np.ndarray):
            str_args += "\n" + np.array2string(a, separator=", ")
        else:
            str_args += " " + str(a)
    separate_with_newline = str_args.split("\n")
    extra_whitespaces_removed = []
    for b in separate_with_newline:
        extra_whitespaces_removed.append(" ".join(b.split()))
    return "\n".join(extra_whitespaces_removed)


def print_debug(*args):
    """Print information with green."""
    print("".join(["\033[1m\033[92m", _preprocess_print(*args), "\033[0m"]))


def print_info(*args):
    """Print information with sky blue."""
    print("".join(["\033[1m\033[94m", _preprocess_print(*args), "\033[0m"]))


def print_info_in_place(*args):
    """Print information with sky blue."""
    print("\r".join(["\033[1m\033[94m", _preprocess_print(*args), "\033[0m"]), end="")


def print_warning(*args):
    """Print a warning with yellow."""
    print("".join(["\033[1m\033[93m", _preprocess_print(*args), "\033[0m"]))


def print_warning_in_place(*args):
    """Print a warning with yellow."""
    print("".join(["\033[1m\033[93m", _preprocess_print(*args), "\033[0m"]), end="")


def print_error(*args):
    """Print error with red."""
    print("".join(["\033[1m\033[91m", _preprocess_print(*args), "\033[0m"]))


def check_values_all_close(values_a, values_b, tolerance=1.0e-8):
    """Check that a series of values are all within a tolerance of their counterparts in another series.

    Args:
        values_a (list|np.ndarray|Pose|PoseStamped): A series of values to be compared with.
        values_b (list|np.ndarray|Pose|PoseStamped): A series of values to be compared to.
        tolerance (float): A shared tolerance for all the comparisons.

    Returns:
        (bool): True if two arrays are equal element-wise within a tolerance.

    Raises:
        NotImplementedError: If the input type is not supported.
        ValueError: If the tolerance is equal or less than 0.
    """
    if tolerance <= 0:
        raise ValueError("Given tolerance {} should be larger than 0".format(tolerance))
    return np.allclose(to_list(values_a), to_list(values_b), atol=tolerance)


def to_list(values):
    """Convert a series of values in various structure to a plain python list.

    Args:
        values (PoseStamped|Pose|Quaternion|list|tuple|np.ndarray): A data structure containing values to be
                                                                    put into a list.

    Returns:
        (list): A list of plain python number types.

    Raises:
        NotImplementedError: If the input type is not supported.
    """
    if isinstance(values, PoseStamped):
        output = to_list(values.pose)
    elif isinstance(values, Pose):
        output = [
            values.position.x,
            values.position.y,
            values.position.z,
            values.orientation.x,
            values.orientation.y,
            values.orientation.z,
            values.orientation.w,
        ]
    elif isinstance(values, Quaternion):
        output = [values.x, values.y, values.z, values.w]
    elif isinstance(values, list) or isinstance(values, tuple):
        output = list(values)
    elif isinstance(values, np.ndarray):
        output = values.tolist()
    else:
        raise NotImplementedError("Type {} cannot be converted to list".format(type(values)))
    return output


def omega_to_list(omega):
    """Put a set of values given in a OmegaConfig into a list.

    Args:
        omega:

    Returns:

    """
    return OmegaConf.to_object(omega)


def load_omega_config(config_name):
    """Load the configs listed in config_name.yaml.

    Args:
        config_name (str): Name of the config file.

    Returns:
        (dict): A dict of configs.
    """
    if "yaml" in config_name:
        assert osp.exists(config_name)
        return OmegaConf.load(config_name)
    return OmegaConf.load(osp.join(osp.dirname(__file__), f"../../config/{config_name}.yaml"))


def save_omega_config(config, config_path):
    OmegaConf.save(config, config_path)


def update_omega_config(config_name, key, value):
    """Update the content of the config file config_name.yaml in the predefined path.
    If the configuration file has not yet been created, create the file and write the specified key value into it.

    If it has been created:
    1) If the `key` is new to the existed configurations, create this key and assign its value with `value`.
    2) If the `key` is already there, override its value with `value`.

    Other keys and their values are not affected, but are passed on to the newly created configuration file which
    overwrites the original file.

    Args:
        config_name (str): Name of the config file not including suffix (.yaml).
        key (Any): Key of the item.
        value (Any): Value of the item whose key is `key`.
    """
    if isinstance(value, np.ndarray):
        value = value.tolist()
    config_item = OmegaConf.create({key: value})
    config_file = osp.join(osp.dirname(__file__), f"../../config/{config_name}.yaml")
    if osp.exists(config_file):
        loaded = OmegaConf.load(config_file)
    else:
        loaded = None
    if loaded:
        if key in loaded:
            OmegaConf.update(loaded, key, value)
        else:
            loaded = OmegaConf.merge(config_item, loaded)
    else:
        loaded = config_item
    OmegaConf.save(loaded, f=config_file)


def merge_config(bridger_config, prior_config):
    bridger_config = load_omega_config(bridger_config)
    prior_config = load_omega_config(prior_config)
    merged_config = OmegaConf.merge(bridger_config, prior_config)
    return merged_config


def init_socket(ip, port):
    """Initialize a socket connection.

    Args:
        ip (str): IP for the socket server.
        port (int): Port of the server that receives the connection.

    Returns:
        (socket.socket): The socket object.
    """
    socket_client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    print_info("Connecting to socket server {}:{} ...".format(ip, port))
    # If the connection cannot be made, raise OSError
    socket_client.connect((ip, port))
    print_info("Socket connected on {}:{}".format(ip, port))
    return socket_client


def check_ollama_service_availability(url, model_id):
    import requests

    payload = {"model": model_id, "prompt": "Hello", "stream": False, "max_tokens": 1}

    try:
        response = requests.post(url, json=payload)
        if response.status_code == 200:
            return True
        else:
            return False
    except requests.ConnectionError:
        return False
    except requests.Timeout:
        return False
    except requests.RequestException:
        return False


def generate_random_string(length=4, characters=string.ascii_letters + string.digits):
    """
    Generate a random string of the specified length using the given characters.

    :param length: The length of the random string (default is 12).
    :param characters: The characters to choose from when generating the string
                      (default is uppercase letters, lowercase letters, and digits).
    :return: A random string of the specified length.
    """
    return "".join(random.choice(characters) for _ in range(length))


def get_unique_tag():
    curr_time = time.strftime("%m%d_%H%M%S", time.localtime())
    random_tag = generate_random_string()
    return f"{curr_time}_{random_tag}"


def sd_position(position):
    """Standardize a position-like object to a (3,) ndarray whose elements represent x, y, and z.

    Args:
        position (np.ndarray|list|Point): A position-like data object.

    Returns:
        np.ndarray: (3,) [x, y, z].

    Raises:
        NotImplementedError: If the input type or shape is not supported.
    """
    if isinstance(position, np.ndarray):
        if position.shape == (3,):
            return position
        elif position.shape == (4, 4):
            return position[:3, 3]
        else:
            raise NotImplementedError
    elif isinstance(position, list) or isinstance(position, tuple):
        return sd_position(np.array(position))
    elif isinstance(position, Point):
        return sd_position(np.array([position.x, position.y, position.z]))
    else:
        raise NotImplementedError


def extend_right(s, max_length, filler=" "):
    """Given a string with length l_0, fill 'spaces' to its right such that its length becomes max_length.
    If l_0 > max_length,  no space will be filled and its length will be unchanged.

    Args:
        s (str): A string.
        max_length (int): Length of the output string.
        filler (str): A string to be filled on the right side of s, default space.

    Returns:
        (str)
    """
    return "{message:{filler}<{width}}".format(message=s, filler=filler, width=max_length)


def pretty_print_configs(cfgs):
    """Print a dict of configurations in a visual friendly and organized way.

    Args:
        cfgs (dict): A dict of configures. The items could be string, number, or a list/tuple.

    Returns:
        None
    """
    max_key_len = 0
    max_value_len = 0
    for key, value in cfgs.items():
        key_str = "{}".format(key)
        if len(key_str) > max_key_len:
            max_key_len = len(key_str)
        if isinstance(value, list) or isinstance(value, tuple):
            for i in value:
                i_str = "{}".format(i)
                if len(i_str) > max_value_len:
                    max_value_len = len(i_str)
        else:
            value_str = "{}".format(value)
            if len(value_str) > max_value_len:
                max_value_len = len(value_str)

    print_info("\n{}{}{}".format("=" * (max_key_len + 1), " ROPORT CONFIGS ", "=" * (max_value_len - 15)))
    for key, value in cfgs.items():
        key_msg = "{message: <{width}}".format(message=key, width=max_key_len)
        empty_key_msg = "{message: <{width}}".format(message="", width=max_key_len)
        if isinstance(value, list) or isinstance(value, tuple):
            for i, i_v in enumerate(value):
                if i == 0:
                    print_info("{}: {}".format(key_msg, i_v))
                else:
                    print_info("{}: {}".format(empty_key_msg, i_v))
        else:
            print_info("{}: {}".format(key_msg, value))
    print_info("{}{}{}\n".format("=" * (max_key_len + 1), " END OF CONFIGS ", "=" * (max_value_len - 15)))


def is_array_like(array):
    """"""
    if isinstance(array, str):
        return False
    return hasattr(array, "__len__") and hasattr(array, "__iter__")


def expect_any_input(hint):
    """Get any kind of user input.

    Args:
        hint (str): Hint to the user.

    Returns:
        Any user input.
    """
    if not isinstance(hint, str):
        hint = str(hint)
    if not hint.endswith(" "):
        hint += " "
    return input(hint)


def expect_yes_no_input(hint, is_yes_default=True):
    """Get user input for a yes/no choice.

    Args:
        hint: str Hint for the user to input.
        is_yes_default: bool If true, 'yes' will be considered as the default when empty input was given.
                        Otherwise, 'no' will be considered as the default choice.

    Returns:
        bool If the choice matches the default return true, otherwise return false.
    """
    if is_yes_default:
        suffix = "(Y/n):"
        default = "yes"
    else:
        suffix = "(y/N):"
        default = "no"
    flag = input(" ".join((hint, suffix))).lower()

    expected_flags = ["", "y", "n"]
    while flag not in expected_flags:
        print_warning(f"Illegal input {flag}, valid inputs should be Y/y/N/n or ENTER for the default: {default}")
        return expect_yes_no_input(hint, is_yes_default)

    if is_yes_default:
        return flag != "n"
    else:
        return flag != "y"


def find_nearest_string(s, candidates):
    matches = difflib.get_close_matches(s, candidates, n=5)
    return matches[0] if matches else None


def is_float_compatible(s):
    """Check if the string can be converted to a float.

    Args:
        s (str): Input string.

    Returns:
        bool: True if the string can be converted to a float, false otherwise.
    """
    s = s.lstrip("-")
    s_dot = s.split(".")
    if len(s_dot) > 2:
        return False
    s_e_plus = s.split("e+")
    if len(s_e_plus) == 2:
        return is_float_compatible("".join(s_e_plus))
    s_e_minus = s.split("e-")
    if len(s_e_minus) == 2:
        return is_float_compatible("".join(s_e_minus))
    s_e = s.split("e")
    if len(s_e) == 2:
        return is_float_compatible("".join(s_e))

    for si in s_dot:
        if not si.isdigit():
            return False
    return True


def try_convert_to_int(s):
    try:
        result = int(s)
        return True, result
    except ValueError:
        return False, None


def remove_trailing_punctuation_and_spaces(s):
    return re.sub(r"[^\w\s]+$", "", s).strip()


def extract_number_and_text(s):
    s = remove_trailing_punctuation_and_spaces(s)

    digit_part_match = re.search(r"(\d+)$", s)

    if digit_part_match:
        digit_part = int(digit_part_match.group(1))
        remaining_text = s[: digit_part_match.start()]
    else:
        digit_part = None
        remaining_text = s

    numbers = (digit_part,) if digit_part is not None else ()
    texts = (remaining_text.strip(),)

    return numbers, texts


def expect_float_input(hint):
    """Get user input for obtaining a float number.

    Args:
        hint (str): Hint for the user to input.

    Returns:
        float: User input value.
    """
    user_input = expect_any_input(hint)
    while not is_float_compatible(user_input):
        print_warning(f"Illegal input '{user_input}', valid input should be a float number")
        return expect_float_input(hint)
    return float(user_input)


def get_image_hwc(image):
    """Get the height, width, and channel of a ndarray image.

    Args:
        image (np.ndarray): The image.

    Returns:
        (int, int, int): Height, width, and channel number of the image.
    """
    assert isinstance(image, np.ndarray), print_error(f"Image type is not ndarray but {type(image)}")
    if len(image.shape) == 2:
        h, w = image.shape
        c = 1
    elif len(image.shape) == 3:
        if image.shape[0] == 3:
            h, w = image.shape[1:]
        elif image.shape[-1] == 3:
            h, w = image.shape[:2]
        else:
            raise ValueError(f"Image of shape {image.shape} is not supported")
        c = 3
    else:
        raise ValueError(f"Image of shape {image.shape} is not supported")
    return h, w, c


def get_circle_centers_and_radii(img):
    """Get the center position and radius of circles in a numpy image.

    Args:
        img (np.ndarray): The image.

    Returns:
        (np.ndarray, np.ndarray): The center positions (N, 2) in pixel coordinate system for N circles;
                                  The radii (N, ) in pixel coordinate system for N circles.
    """
    assert isinstance(img, np.ndarray), print_error(f"Image type is not ndarray but {type(img)}")
    centers = []
    radii = []
    gray_img = cv.medianBlur(cv.cvtColor(img, cv.COLOR_BGR2GRAY), 5)
    rows, columns, _ = get_image_hwc(gray_img)
    circles = cv.HoughCircles(
        gray_img,
        cv.HOUGH_GRADIENT,
        1,
        rows / 8,
        param1=100,
        param2=30,
        minRadius=80,
        maxRadius=300,
    )
    if circles is not None:
        circles = np.uint16(np.around(circles))
        for circle in circles[0, :]:
            centers.append([circle[0], circle[1]])
            radii.append([circle[2]])
        return centers, radii
    return None, None


def timeit(func):
    """A timer decorator."""

    @wraps(func)
    def timeit_wrapper(*args, **kwargs):
        start_time = time.perf_counter()
        result = func(*args, **kwargs)
        end_time = time.perf_counter()
        total_time = end_time - start_time
        frequency = 1.0 / total_time
        print_info(f"Function {func.__name__} took {total_time:.2f} seconds ({frequency:.2f} Hz)")
        return result

    return timeit_wrapper


def append_two_dim_dict(target_dict, parent_key, child_key, child_value):
    """Append the two dim val into a dictionary

    Args:
        target_dict (dict): Dict
        parent_key: The first dim key
        child_key: The second dim key
        child_value:

    Returns:
        dict: {key_parent:{key_child:val}}
    """
    if parent_key in target_dict:
        target_dict[parent_key].update({child_key: child_value})
    else:
        target_dict.update({parent_key: {child_key: child_value}})


def get_patch_mask_bbox(mask):
    """Get the patch mask and bounding box from the image mask.

    Args:
        mask (list[list[bool|int]]):mask for the whole image with values be 0 (not masked) or 1 (masked).
               The derived mask is a (image_height, image_width) list.

    Returns:
        patch_mask (list[list[bool|int]]):Mask for the patch image with values be 0 (not masked) or 1 (masked).

        patch_bbox (list[list[bool|int]]):BBox list for the patch image. The list format is
                                                [top_left_x, top_left_y, bottom_right_x, bottom_right_y]
    """
    foreground_mask_list = np.where(np.array(mask) > 0)
    top_left_x = min(foreground_mask_list[1])
    top_left_y = min(foreground_mask_list[0])
    bottom_right_x = max(foreground_mask_list[1])
    bottom_right_y = max(foreground_mask_list[0])
    patch_bbox = [top_left_x, top_left_y, bottom_right_x, bottom_right_y]
    patch_mask = mask[top_left_y:bottom_right_y, top_left_x:bottom_right_x]
    return patch_mask, patch_bbox


def find_two_masks_intersection_area(mask_a, mask_b):
    """Finds whether there is overlapping between the two masks.
    The return represents the number of pixels in the overlapped area.

    Args:
       mask_a (list[list[bool|int]]): Mask for the whole image with values be 0 (not masked) or 1 (masked).
       mask_b (list[list[bool|int]]): Mask for the whole image with values be 0 (not masked) or 1 (masked).

    Returns:
       int: The number of pixels at the intersection of the two masks.
    """
    return get_mask_area(np.bitwise_and(mask_a, mask_b))


def get_mask_area(mask):
    """Acquire the number of pixels in the masked area.

    Args:
        mask (list[list[bool|int]]): The mask whose values are either 0 (not masked) or 1 (masked) for the entire image.

    Returns:
        int: The number of masked pixels.
    """
    return len(np.argwhere(mask == 1)[:, ::-1])


def download_file(remote_url, local_path):
    """Download a file to local path from the remote url.

    Args:
        remote_url (str):
        local_path (str):

    Returns:
        None
    """
    from urllib import request

    request.urlretrieve(remote_url, local_path)


def get_episode_directories(path):
    directories = sorted(os.listdir(path))
    return [osp.join(path, d) for d in directories if osp.isdir(osp.join(path, d))]


def from_pickle(path, load_img=True):
    import pickle

    with open(path, "rb") as f:
        data = pickle.load(f)

    if not load_img:
        for k, v in data.items():
            if "camera" in k:
                data[k] = None
    return data


def iterate_pkl(episode_folder_path, load_img, skip_frames=0, workers=32):
    """
    Iterates through pickle files in a given folder, optionally skipping frames,
    and loads their content using multithreading.

    Args:
        episode_folder_path (str): Path to the folder containing pickle files.
        load_img (bool): Whether to load images from the pickle files.
        skip_frames (int, optional): Number of frames to skip between files. Defaults to 0 (no skipping).
        workers (int, optional): Number of worker threads to use for loading files. Defaults to 32.

    Returns:
        list: A list of dictionaries, where each dictionary contains data from a pickle file.
              If `load_img` is False, the dictionary will also include the `file_path`.

    Raises:
        AssertionError: If `skip_frames` is negative.
        Exception: Prints an error message and skips files that fail to load.
    """
    import concurrent

    assert skip_frames >= 0
    pkl_file_names = os.listdir(episode_folder_path)
    pkl_file_names = sorted([f for f in pkl_file_names if f.endswith(".pkl")])
    pkl_file_names = pkl_file_names[:: skip_frames]

    data = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as executor:
        futures = {
            executor.submit(from_pickle, osp.join(episode_folder_path, file), load_img): (i, file)
            for i, file in enumerate(pkl_file_names)
        }
        for future in futures:  # futures is a dict with future as key and (i, file) as value
            try:
                i, file = futures[future]
                data.append(future.result())
            except Exception:
                print_error(f"Failed to load {file}")

    return data


def number_to_chinese(num):
    chinese_num_map = {
        "0": "零",
        "1": "一",
        "2": "二",
        "3": "三",
        "4": "四",
        "5": "五",
        "6": "六",
        "7": "七",
        "8": "八",
        "9": "九",
    }
    units = ["", "十", "百", "千"]
    big_units = ["", "万", "亿"]

    def sub_convert(sub_num):
        result = ""
        unit_idx = 0
        while sub_num > 0:
            digit = sub_num % 10
            if digit != 0 or unit_idx == 0:
                result = chinese_num_map[str(digit)] + units[unit_idx] + result
            elif result and result[0] != "零":
                result = "零" + result
            sub_num //= 10
            unit_idx += 1
        return result

    result = ""
    big_unit_idx = 0
    is_int, int_num = try_convert_to_int(num)
    if not is_int:
        return num

    while int_num > 0:
        sub_result = sub_convert(int_num % 10000)
        if sub_result:
            result = sub_result + big_units[big_unit_idx] + result
        int_num //= 10000
        big_unit_idx += 1

    return result.strip("零")


def convert_numbers_to_words(text):
    import re

    def number_to_words(match):
        num = match.group(0)
        return number_to_chinese(num)

    text_with_words = re.sub(r"\d+", number_to_words, text)
    return text_with_words


def get_file_path_with_name_suffix(input_path, suffix):
    base_name = osp.basename(input_path)
    return osp.join(osp.dirname(input_path), base_name.split('.')[0] + suffix + "." + base_name.split(".")[-1])


def replace_placeholders_with_braces(text, values):
    placeholder_pattern = re.compile(r"@\{(\d+)}")

    def replacer(match):
        index = int(match.group(1)) - 1
        if index < len(values):
            return str(values[index])
        else:
            raise IndexError(f"Placeholder @{index + 1} is out of range for the provided list.")

    return placeholder_pattern.sub(replacer, text)


def get_memory_usage_ratio():
    mem_info = psutil.virtual_memory()
    total_memory = mem_info.total
    used_memory = mem_info.used
    memory_usage_ratio = used_memory / total_memory
    return memory_usage_ratio


def get_gpu_info():
    try:
        result = subprocess.run(
            ["nvidia-smi", "--query-gpu=memory.total,memory.free", "--format=csv,noheader,nounits"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )

        if result.returncode != 0:
            print_error(f"Error running nvidia-smi: {result.stderr}")
            return None

        gpu_info = []
        lines = result.stdout.strip().split("\n")
        for line in lines:
            total_memory, free_memory = map(int, line.split(", "))
            gpu_info.append(
                {"total_memory": total_memory, "free_memory": free_memory, "used_memory": total_memory - free_memory}
            )

        return gpu_info
    except Exception as e:
        print_error(f"An error occurred: {e}")
        return None


def assert_value_in_list(value, value_list):
    assert value in value_list, print_error(f"Value {value} should be in list: {value_list}")


def load_yaml(yaml_path):
    with open(yaml_path, "r") as stream:
        data = yaml.load(stream, yaml.FullLoader)
    return data


def create_reverse_mapping(d):
    return {v: k for k, v in d.items()}


class WandBLogger(object):
    def __init__(self, config):
        self.config = config

        if self.config["is_resumed"]:
            self.run = wandb.init(
                reinit=True,
                project=self.config["project"],
                dir=self.config["output_dir"],
                name=self.config["exp_name"],
                id=self.config["exp_name"],
                resume="must",
                settings=wandb.Settings(
                    start_method="thread",
                    _disable_stats=True,
                ),
                mode="online",
            )
            self.logging_step = self.config["step"]
        else:
            self.run = wandb.init(
                reinit=True,
                project=self.config["project"],
                dir=self.config["output_dir"],
                name=self.config["exp_name"],
                id=self.config["exp_name"],
                settings=wandb.Settings(
                    start_method="thread",
                    _disable_stats=True,
                ),
                mode="online",
            )
            self.logging_step = 0

    def log(self, *args, **kwargs):
        self.run.log(*args, **kwargs, step=self.logging_step)

    def step(self):
        self.logging_step += 1
