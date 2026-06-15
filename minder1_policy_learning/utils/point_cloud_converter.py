import numpy as np

def fast_read_points(msg, field_names=("x", "y", "z"), skip_nans=True):
    """
    快速解析 PointCloud2 消息，直接将数据转换为 NumPy 数组。

    Args:
        msg: sensor_msgs/PointCloud2 消息
        field_names: 要提取的字段 (默认为 "x", "y", "z")
        skip_nans: 是否跳过包含 NaN 的点

    Returns:
        points_np: NumPy 数组，形状为 (N, len(field_names))
    """
    # 获取字段的偏移和数据类型
    offsets = []
    for field in msg.fields:
        if field.name in field_names:
            if field.datatype == 7:  # FLOAT32 类型
                offsets.append(field.offset)
            else:
                raise NotImplementedError(f"Field datatype {field.datatype} is not supported")

    # 每个点的总字节大小
    point_step = msg.point_step
    num_points = len(msg.data) // point_step

    # 检查数据是否完整
    if len(msg.data) % point_step != 0:
        raise ValueError(f"PointCloud2 data length ({len(msg.data)}) is not a multiple of point_step ({point_step})")

    # 创建一个 NumPy 数组表示原始二进制数据
    data = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, point_step)

    # 提取所需字段
    points = np.zeros((num_points, len(field_names)), dtype=np.float32)
    for i, offset in enumerate(offsets):
        points[:, i] = data[:, offset:offset+4].view(np.float32).flatten()

    # 跳过包含 NaN 的点
    if skip_nans:
        points = points[~np.isnan(points).any(axis=1)]

    return points