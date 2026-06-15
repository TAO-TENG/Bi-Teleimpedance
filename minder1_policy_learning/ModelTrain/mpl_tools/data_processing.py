import torch
import numpy as np


def create_image_grid(images, num_cols=None):
    n, c, h, w = images.shape

    if num_cols is None:
        num_cols = int(np.ceil(np.sqrt(n)))

    num_rows = int(np.ceil(n / num_cols))

    grid_image = torch.zeros((c, num_rows * h, num_cols * w), dtype=images.dtype, device=images.device)

    for idx in range(n):
        row = idx // num_cols
        col = idx % num_cols
        grid_image[:, row * h:(row + 1) * h, col * w:(col + 1) * w] = images[idx]

    grid_image_np = grid_image.permute(1, 2, 0).cpu().numpy()
    grid_image_np = (grid_image_np + 1.0) / 2.0
    return (grid_image_np * 255).astype(np.uint8)


def visualize_image_with_cv2(img, title="Image"):
    import cv2

    assert isinstance(img, np.ndarray)
    img = img.astype(np.uint8)
    cv2.imshow(title, img)
    cv2.waitKey(100)


def normalize_array(a, a_min, a_max):
    """Normalize the array values to be inside [-1, 1] with given lower and upper limits.

    :param a: Array
    :param a_min: Lower bound
    :param a_max: Upper bound
    :return:
    """
    a_clipped = np.clip(a, a_min, a_max)
    return (a_clipped - a_min) / (a_max - a_min + 1e-8) * 2.0 - 1


def undo_normalize_array(a, a_min, a_max):
    a = (a + 1.0) / 2.0
    return a * (a_max - a_min + 1e-8) + a_min


def standardize_quaternion(pose_array):
    """
     Standardizes a NumPy array containing position and quaternion data.

     This function takes a NumPy array that contains position and quaternion data
     ([x, y, z, qx, qy, qz, qw] repeated once or twice). It ensures that the w-component
     (real part) of the quaternion is non-negative. If it is negative, the quaternion is negated.

     :param pose_array: A NumPy array of shape (..., 7) or (..., 14).
                        Each row represents [x, y, z, qx, qy, qz, qw].
     :return: A standardized NumPy array with the same shape as the input.
     :raises ValueError: If the input shape is invalid.
     """
    if not isinstance(pose_array, np.ndarray):
        raise ValueError("Input must be a NumPy array.")

    if pose_array.shape[-1] not in [7, 14]:
        raise ValueError(
            f"Last dimension of the pose array should be 7 or 14, but {pose_array.shape[-1]} was given."
        )

    # Copy the input to avoid modifying the original array
    pose_array = pose_array.copy()

    # Standardize the first quaternion (always present)
    if pose_array.shape[-1] >= 7:
        qw1 = pose_array[..., 6]  # Real part of the first quaternion
        negative_mask = qw1 < 0
        pose_array[..., 3:7][negative_mask] *= -1  # Negate the entire quaternion if qw < 0

    # Standardize the second quaternion (if present)
    if pose_array.shape[-1] == 14:
        qw2 = pose_array[..., -1]  # Real part of the second quaternion
        negative_mask = qw2 < 0
        pose_array[..., 10:14][negative_mask] *= -1  # Negate the entire quaternion if qw < 0

    return pose_array

def standardize_quaternion_q(quat_array):
    if not isinstance(quat_array, np.ndarray):
        raise ValueError("Input must be a NumPy array.")

    if quat_array.shape[-1] not in [4, 8]:
        raise ValueError(
            f"Last dimension of the pose array should be 4 or 8, but {quat_array.shape[-1]} was given."
        )

    # Copy the input to avoid modifying the original array
    quat_array = quat_array.copy()

    # Standardize the first quaternion (always present)
    if quat_array.shape[-1] >= 4:
        qw1 = quat_array[..., 3]  # Real part of the first quaternion
        negative_mask = qw1 < 0
        quat_array[..., :4][negative_mask] *= -1  # Negate the entire quaternion if qw < 0

    # Standardize the second quaternion (if present)
    if quat_array.shape[-1] == 8:
        qw2 = quat_array[..., -1]  # Real part of the second quaternion
        negative_mask = qw2 < 0
        quat_array[..., 4:8][negative_mask] *= -1  # Negate the entire quaternion if qw < 0

    return quat_array
