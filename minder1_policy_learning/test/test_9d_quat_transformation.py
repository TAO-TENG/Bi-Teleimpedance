import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import PoseStamped

# 你的代码：将 PoseStamped 消息的四元数转换为 9D 表示
def quaternion_to_9d(msg):
    """
    Converts a ROS2 PoseStamped message into a 9D pose representation.
    """
    q = np.array([
        msg.pose.orientation.x,
        msg.pose.orientation.y,
        msg.pose.orientation.z,
        msg.pose.orientation.w,
    ])
    # Normalization
    q = q / np.linalg.norm(q)
    r_mat = R.from_quat(q).as_matrix()[:, :2].flatten()  # Extract first two columns of the rotation matrix
    return np.array([
        msg.pose.position.x,
        msg.pose.position.y,
        msg.pose.position.z,
        r_mat[0], r_mat[1],
        r_mat[2], r_mat[3],
        r_mat[4], r_mat[5]
    ])

# 我的代码：从 9D 表示还原回 PoseStamped 消息
def convert_9d_pose_to_posestamped(ee_pose_9d, frame_id="world", timestamp=None):
    """
    Converts a 9D pose representation back into a ROS2 PoseStamped message.
    """
    pose_msg = PoseStamped()
    # Set header information
    pose_msg.header.frame_id = frame_id
    if timestamp is not None:
        pose_msg.header.stamp = timestamp

    # Set position from the 9D pose
    pose_msg.pose.position.x = ee_pose_9d[0]
    pose_msg.pose.position.y = ee_pose_9d[1]
    pose_msg.pose.position.z = ee_pose_9d[2]

    # Extract rotation matrix elements
    r11, r12 = ee_pose_9d[3], ee_pose_9d[4]
    r21, r22 = ee_pose_9d[5], ee_pose_9d[6]
    r31, r32 = ee_pose_9d[7], ee_pose_9d[8]

    # First two columns of the rotation matrix
    col1 = np.array([r11, r21, r31])
    col2 = np.array([r12, r22, r32])

    # Compute the third column using cross product to ensure orthonormality
    col3 = np.cross(col1, col2)
    col3 = col3 / np.linalg.norm(col3)  # Normalize to unit vector

    # Reconstruct the full 3x3 rotation matrix
    rotation_matrix = np.column_stack((col1, col2, col3))

    # Convert the rotation matrix to a quaternion
    quaternion = R.from_matrix(rotation_matrix).as_quat()

    # Assign quaternion to the PoseStamped message
    pose_msg.pose.orientation.x = quaternion[0]
    pose_msg.pose.orientation.y = quaternion[1]
    pose_msg.pose.orientation.z = quaternion[2]
    pose_msg.pose.orientation.w = quaternion[3]

    return pose_msg

# 测试程序
if __name__ == "__main__":
    # 定义一个初始的 PoseStamped 消息
    pose_msg = PoseStamped()
    pose_msg.pose.position.x = 1.0
    pose_msg.pose.position.y = 2.0
    pose_msg.pose.position.z = 3.0
    pose_msg.pose.orientation.x = 0.0
    pose_msg.pose.orientation.y = 0.0
    pose_msg.pose.orientation.z = 0.7071068
    pose_msg.pose.orientation.w = 0.7071068

    # Step 1: 使用你的代码将四元数转换为 9D 表示
    pose_9d = quaternion_to_9d(pose_msg)
    print("9D 表示:", pose_9d)

    # Step 2: 使用我的代码将 9D 表示转换回 PoseStamped 消息
    restored_pose_msg = convert_9d_pose_to_posestamped(pose_9d)

    # 输出原始和还原的四元数对比
    print("原始四元数:")
    print(f"x: {pose_msg.pose.orientation.x}, y: {pose_msg.pose.orientation.y}, "
          f"z: {pose_msg.pose.orientation.z}, w: {pose_msg.pose.orientation.w}")

    print("还原四元数:")
    print(f"x: {restored_pose_msg.pose.orientation.x}, y: {restored_pose_msg.pose.orientation.y}, "
          f"z: {restored_pose_msg.pose.orientation.z}, w: {restored_pose_msg.pose.orientation.w}")

    # 对比误差
    original_q = np.array([
        pose_msg.pose.orientation.x,
        pose_msg.pose.orientation.y,
        pose_msg.pose.orientation.z,
        pose_msg.pose.orientation.w
    ])
    restored_q = np.array([
        restored_pose_msg.pose.orientation.x,
        restored_pose_msg.pose.orientation.y,
        restored_pose_msg.pose.orientation.z,
        restored_pose_msg.pose.orientation.w
    ])
    error = np.linalg.norm(original_q - restored_q)
    print(f"四元数还原误差: {error}")