# minder1_policy_learning

## Scripts

### 1_convert_rosbag.py

The program will search for all subdirectories in `~/<db3_dir>` which contain one `metadata.yaml` and one `.db3` file, 
traverse all subdirectories in order, and convert each `.db3` file to `.pkl` files. The `~/<db3_dir>/pkl` folder will be 
used as the storage path for the output pkl files, one for a frame.

For example, a `<db3_dir>`'s structure could look like this:

```text
├── rosbag2_2024_12_11-12_53_54
│   ├── metadata.yaml
│   └── rosbag2_2024_12_11-12_53_54_0.db3
├── rosbag2_2024_12_11-12_56_45
│   ├── metadata.yaml
│   └── rosbag2_2024_12_11-12_56_45_0.db3
├── rosbag2_2024_12_11-12_58_00
│   ├── metadata.yaml
│   └── rosbag2_2024_12_11-12_58_00_0.db3
...
```

Generated `pkl` folder's structure is like this (the config file used during conversion is also saved):

```text
.
├── rosbag2_2024_12_11-12_53_54_0
│   ├── 2024-12-11T12-53-55-802416.pkl
│   ├── 2024-12-11T12-53-55-837394.pkl
│   ├── 2024-12-11T12-53-55-871664.pkl
│   ├── ...
├── rosbag2_2024_12_11-12_56_45_0
├── rosbag2_2024_12_11-12_58_00_0
...
└── shared.yaml
```

For each pkl file, its content is a dict:

| Field           | Type    | Shape         | Explanation                                                                             |
|-----------------|---------|---------------|-----------------------------------------------------------------------------------------|
| camera_1        | ndarray | (180, 320, 3) | Left wrist camera BGR image                                                             |
| camera_2        | ndarray | (180, 320, 3) | Right wrist camera BGR image                                                            |
| camera_3        | ndarray | (180, 320, 3) | Head camera BGR image                                                                   |
| camera_4        | ndarray | (180, 320, 3) | Chest camera BGR image                                                                  |
| camera_5        | ndarray | (180, 320)    | Chest camera depth image                                                                |
| joint_positions | ndarray | (16,)         | Left arm q (7,) + left gripper state (1,) + Right arm q (7,) + right gripper state (1,) |
| ee_poses        | ndarray | (14,)         | Left end-effector TCP pose (7,) + right end-effector TCP pose (7,)                      |
| ee_wrenches     | ndarray | (12,)         | Left FT sensor wrench (6,) + right FT sensor wrench (6,)                                |
| control         | ndarray | (16,)         | Left arm q (7,) + left gripper state (1,) + Right arm q (7,) + right gripper state (1,) |
| completeness    | float64 |               | Task completeness in range (-1, 1), where -1 is for not complete; 1 is completed        |

**Notes**:

- For arm joint positions, their values are unnormalized joints' physical readings;
- For gripper joint state, its value is either 0.0 (fully close) or 1.0 (fully open), which is the commanded state;
- For poses, their values are unnormalized (x, y, z, qx, qy, qz, qw);
- For wrenches,  their values are unnormalized readings (fx, fy, fz, tx, ty, tz);