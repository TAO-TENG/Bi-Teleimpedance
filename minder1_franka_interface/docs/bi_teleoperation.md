# `bi_teleoperation` 实验使用手册

> 在不修改任何现有 `teleoperation` 代码的前提下新增的一套**双向遥操作**实验。
> 与现有 `teleoperation` 实验并存、互不影响，通过 `experiment_type: "bi_teleoperation"` 选用。

---

## 1. 这是什么？

`bi_teleoperation` 是 `minder1_franka_interface` 的一个新实验类型，相比原 `teleoperation`：

| | 原 `teleoperation` | 新 `bi_teleoperation` |
|---|---|---|
| Leader → Follower | pose, velocity | pose, velocity, **K_tele（刚度）** |
| Follower → Leader | force | **D_tele（阻尼）**, force |
| K/D 来源 | 各端 launch 里固定 | 可由对端发，也可由**上层 Python 直接下发** |
| 通道分工 | 写死在代码 + msg_helper 转发器 | **launch 参数**配置，运行时灵活切换 |
| 上层 Python 状态接口 | 无 | 每臂发布 `upper_state_*`（pose / velocity / force / K / D）|
| 转发器 | 必须启 `minder1_msg_helper` | 各实验**直接订阅对端 topic**，无需转发器 |

核心抽象是 **`BiTeleoperationIO`** —— 一个声明式 ROS I/O 层：

```
┌────────────── BiTeleoperationExperiment ──────────────┐
│                                                       │
│  ┌─ apply map ─────────────────────────────────┐      │
│  │  pose      ← inbound channel "peer_pose"   │      │
│  │  velocity  ← inbound channel "peer_velocity"│     │
│  │  stiffness ← inbound channel "peer_stiffness"│    │
│  │  damping   ← (empty, not applied)           │      │
│  │  wrench    ← (empty, not applied)           │      │
│  └──────────────────────────────────────────────┘     │
│                                                       │
│  ┌─ outbound channels ─────────────────────────┐      │
│  │  self_wrench    → ~/.../self_wrench         │      │
│  │  self_damping   → ~/.../self_damping        │      │
│  │  upper_state_*  → ~/.../upper_state_*       │      │
│  └──────────────────────────────────────────────┘     │
└───────────────────────────────────────────────────────┘
```

要切换 "K_tele 来自对端" ↔ "K_tele 来自 Python"，**只需改 launch 里 `apply.stiffness` 指向哪个 inbound channel**，无需重编 C++。

---

## 2. 文件位置一览

| 路径 | 说明 |
|---|---|
| `minder1_franka_interface/include/exp_interface/bi_teleoperation_io.h` | IO 层声明 |
| `minder1_franka_interface/src/exp_interface/bi_teleoperation_io.cpp` | IO 层实现 |
| `minder1_franka_interface/include/exp_interface/bi_teleoperation_experiment.h` | 实验类声明 |
| `minder1_franka_interface/src/exp_interface/bi_teleoperation_experiment.cpp` | 实验类实现 + 工厂自注册 |
| `minder1_bringup/launch/impedance_bi_teleoperation_control.launch.py` | 启动入口 |
| `minder1_franka_interface/CMakeLists.txt` | 仅在 `${PROJECT_NAME}_LIB` 源文件列表追加两行 |

> 原 `teleoperation_experiment.cpp` / `_controller.hpp` / `impedance_experiment_base.cpp` 等**一行未改**。

---

## 3. 快速运行

### 3.1 编译

```bash
cd ~/ros2_ws
colcon build --packages-select minder1_franka_interface minder1_bringup
source install/setup.bash
```

### 3.2 启动

```bash
ros2 launch minder1_bringup impedance_bi_teleoperation_control.launch.py
```

会拉起 4 个 `minder1_franka_interface` 节点（2 个 leader + 2 个 follower），1 个 `key_publisher_terminal`，1 个 `ros_qt_node`，1 个 `robot_state_publisher`。**不**启动 `minder1_msg_helper`。

> 默认连接的 Franka IP：left_arm=103, right_arm=104, left_leader_arm=101, right_leader_arm=102。需要改请直接编辑 launch 文件 IP 字段。

### 3.3 操作键

`key_publisher_terminal` 窗口里：

| 键 | 状态机动作 |
|---|---|
| `s` / `S` | `IDLE → MOVING_TO_INIT`（移动到初始位姿）；再按一次：`WAIT_FOR_START → TELEOPERATION_RUNNING` |
| `p` / `P` | `RUNNING ⇄ PAUSED` |
| `q` / `Q` | `STOP`（停止实验）|
| `x` / `X` | `RESET`（回到 IDLE）|
| `i` / `I` | 打印当前状态 |

典型流程：上电 → 启 launch → 按 `s` 进入初始化 → 等机器人到位后按 `s` 进入双向遥操作。

---

## 4. 话题映射（默认 launch 给出的拓扑）

每个臂的节点名 = `control_interface`，命名空间 = arm namespace（例：`/left_arm`）。下表中 `~` 等价 `/<arm_namespace>/control_interface`。

### 4.1 Leader（如 `left_leader_arm`）

| 方向 | Channel 名 | Topic | 类型 | 消费者 |
|---|---|---|---|---|
| out | `self_pose` | `~/bi_teleoperation/self_pose` | `PoseStamped` | follower 订阅 |
| out | `self_velocity` | `~/bi_teleoperation/self_velocity` | `WrenchStamped` | follower 订阅 |
| out | `self_stiffness` | `~/bi_teleoperation/self_stiffness` | `WrenchStamped` | follower 订阅 |
| in  | `peer_wrench` | `/left_arm/control_interface/bi_teleoperation/self_wrench` | `WrenchStamped` | → `external_target_wrench_` |
| in  | `peer_damping` | `/left_arm/control_interface/bi_teleoperation/self_damping` | `WrenchStamped` | → `adpt_imp_->target_D_` & `D()` |
| in  | `python_damping` | `/python_cmd/left_leader/damping` | `WrenchStamped` | 默认未应用，见 §6.2 |
| out | `upper_state_pose/velocity/force/K/D` | `~/bi_teleoperation/upper_state_*` | Pose/Wrench | 上层 Python 读 |

Leader 默认 `variable_impedance_type: "high_constant"`（这个分支会把 `external_target_wrench_` 当成期望力反馈作用进去；用 `tele_leader_constant` 反而**收不到力反馈**——见 §7.4）。

### 4.2 Follower（如 `left_arm`）

| 方向 | Channel 名 | Topic | 类型 | 消费者 |
|---|---|---|---|---|
| in  | `peer_pose` | `/left_leader_arm/control_interface/bi_teleoperation/self_pose` | `PoseStamped` | → `external_target_pose_` |
| in  | `peer_velocity` | `/left_leader_arm/control_interface/bi_teleoperation/self_velocity` | `WrenchStamped` | → `external_target_velocity_` |
| in  | `peer_stiffness` | `/left_leader_arm/control_interface/bi_teleoperation/self_stiffness` | `WrenchStamped` | → `adpt_imp_->target_K_` & `K()` |
| in  | `python_stiffness` | `/python_cmd/left_follower/stiffness` | `WrenchStamped` | 默认未应用，见 §6.2 |
| out | `self_wrench` | `~/bi_teleoperation/self_wrench` | `WrenchStamped` | leader 订阅 |
| out | `self_damping` | `~/bi_teleoperation/self_damping` | `WrenchStamped` | leader 订阅 |
| out | `upper_state_*` | `~/bi_teleoperation/upper_state_*` | Pose/Wrench | 上层 Python 读 |

Follower 默认 `variable_impedance_type: "tele_follower_constant"`。

### 4.3 Stiffness / Damping 在 `WrenchStamped` 里的编码

`force.x/y/z`  → 平动 3 维对角值
`torque.x/y/z` → 旋转 3 维对角值

例：要把所有方向刚度都设成 500，发一个 `WrenchStamped`：
```python
msg.wrench.force.x = 500.0
msg.wrench.force.y = 500.0
msg.wrench.force.z = 500.0
msg.wrench.torque.x = 500.0
msg.wrench.torque.y = 500.0
msg.wrench.torque.z = 500.0
```

---

## 5. 参数总览

每个 arm node 接受以下 `bi_teleoperation.*` 参数（launch 里 `bi_tele_params()` 自动展开）：

| 参数 | 类型 | 说明 |
|---|---|---|
| `bi_teleoperation.role` | string | `"leader"` 或 `"follower"`（仅信息性，不影响逻辑） |
| `bi_teleoperation.frame_id` | string | 默认 `"tcp"`，所有 outbound 消息用它做 frame_id |
| `bi_teleoperation.inbound_channels` | `string[]` | 入站通道名列表 |
| `bi_teleoperation.outbound_channels` | `string[]` | 出站通道名列表 |
| `bi_teleoperation.inbound.<name>.type` | string | `pose` / `velocity` / `wrench` / `stiffness` / `damping` |
| `bi_teleoperation.inbound.<name>.topic` | string | 订阅的 topic 名（建议**绝对路径**） |
| `bi_teleoperation.outbound.<name>.type` | string | 同上 |
| `bi_teleoperation.outbound.<name>.topic` | string | 发布的 topic 名，支持 `~/...` |
| `bi_teleoperation.outbound.<name>.source` | string | 见下表 |
| `bi_teleoperation.apply.{pose,velocity,wrench,stiffness,damping}` | string | 指向 inbound channel 名；空字符串 = 不应用 |

### Outbound `source` 取值

| source | 数据 | 适用通道类型 |
|---|---|---|
| `actual_position` | `arm_->tcp->actual->position.T()` | `pose` |
| `actual_velocity` | `arm_->tcp->actual->vel` | `velocity` |
| `actual_force` | `arm_->tcp->actual->force` | `wrench` |
| `param_stiffness` | `adpt_imp_->K()`（当前生效的刚度） | `stiffness` |
| `param_damping` | `adpt_imp_->D()`（当前生效的阻尼） | `damping` |

---

## 6. 常见调整场景

### 6.1 改 K_tele / D_tele 的默认值

K_tele、D_tele 是 leader 端 `param_stiffness` / follower 端 `param_damping` 出去的东西，**本质上就是该臂当下生效的阻抗参数**。默认值来自每臂 launch 块里的：

```python
"stiffness_tcp": [300.0, 300.0, 300.0, 20.0, 20.0, 20.0],
"damping_tcp":   [20.0,  20.0,  20.0,  3.0,  3.0,  3.0],
```

以及 `variable_impedance.yaml` 里对应算法（`tele_follower_constant`、`high_constant` 等）的子节。**改默认值就改这里**。

### 6.2 让 Python 接管 K_tele（不再由对端发）

只改 launch，**不动 C++**。

**A. 把 follower 的 `apply.stiffness` 切到 `python_stiffness`**

在 `impedance_bi_teleoperation_control.launch.py` 的 `follower_block` 里：

```python
apply = {
    "pose":      "peer_pose",
    "velocity":  "peer_velocity",
    "stiffness": "python_stiffness",   # ← 原来是 "peer_stiffness"
}
```

**B. Python 端发布到对应 topic**

```python
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import WrenchStamped

rclpy.init()
node = Node('k_tele_publisher')
pub = node.create_publisher(WrenchStamped, '/python_cmd/left_follower/stiffness', 10)
msg = WrenchStamped()
msg.header.frame_id = "tcp"
msg.wrench.force.x = msg.wrench.force.y = msg.wrench.force.z = 600.0
msg.wrench.torque.x = msg.wrench.torque.y = msg.wrench.torque.z = 30.0
# loop publishing at e.g. 100 Hz...
```

**C. 验证**

```bash
ros2 topic echo /left_arm/control_interface/bi_teleoperation/upper_state_K
```
应看到刚度被 Python 值覆盖。

**D 类似地接管 D_tele**：把 leader 的 `apply.damping` 切到 `python_damping`，再发 `/python_cmd/left_leader/damping`。

### 6.3 上层 Python 实时读取机器人状态

每臂自带一组 `upper_state_*` 出站通道，开箱即用：

| Topic | 类型 | 内容 |
|---|---|---|
| `~/bi_teleoperation/upper_state_pose` | `PoseStamped` | TCP 实际位姿 |
| `~/bi_teleoperation/upper_state_velocity` | `WrenchStamped` | TCP 实际速度 (6 维) |
| `~/bi_teleoperation/upper_state_force` | `WrenchStamped` | TCP 实际接触力 (6 维) |
| `~/bi_teleoperation/upper_state_K` | `WrenchStamped` | 当前生效刚度 |
| `~/bi_teleoperation/upper_state_D` | `WrenchStamped` | 当前生效阻尼 |

Python 订阅例：
```python
node.create_subscription(
    PoseStamped,
    '/left_arm/control_interface/bi_teleoperation/upper_state_pose',
    cb, 10)
```

### 6.4 新增一种交换数据（例：让 follower 也回报某个标量给 leader）

1. **挑通道类型**：只要数据能塞进 `WrenchStamped` 的 6 维，就用 `velocity` / `wrench` / `stiffness` / `damping` 任意之一（语义自洽即可）。
2. **加 outbound**：在 follower 的 `outbound` 列表里加一项：
   ```python
   {"name": "self_metric", "type": "velocity", "topic": "~/bi_teleoperation/self_metric", "source": "actual_velocity"},
   ```
   （`source` 必须是 §5 表里已支持的之一。如果你需要的 source 不在表里，得在 `bi_teleoperation_experiment.cpp::publishOutbound()` 里加一行映射。）
3. **加 inbound**：在 leader 的 `inbound` 列表里加：
   ```python
   {"name": "peer_metric", "type": "velocity", "topic": f"{LEFT_FOLLOWER_PREFIX}/bi_teleoperation/self_metric"},
   ```
4. **如果要让它真的进控制**：在 leader 的 `apply` 字典里指定某个标准 key 指向 `peer_metric`（目前 apply 只支持 5 个标准 key：pose / velocity / wrench / stiffness / damping）。如果是纯监控数据，留在 IO 里供日后扩展即可。

### 6.5 在线改 IP / 初始位姿 / Y 轴偏置

参考 launch 文件里每臂 parameters 块的：
- `robot_ip_parameter_name: "192.168.0.10x"`
- `start_tcp_position: [...]`（4×4 矩阵展平，**列主序**）
- `Y_axis_bias`（follower 的 y 轴叠加偏置）

---

## 7. 调试与运行注意事项

### 7.1 检查实验是否正确注册

启动后日志里应该出现：
```
[ExperimentFactory] Initialized with 3 experiment types
[ExperimentFactory] Creating experiment: bi_teleoperation
[BiTeleoperationIO] configured: role=follower, inbound=4, outbound=7, apply{pose=peer_pose,vel=peer_velocity,wrench=,K=peer_stiffness,D=}
```

如果没看到 `Creating experiment: bi_teleoperation`：
1. 确认 `experiment_type` 参数已被读到（log 里能看到）
2. 确认 `libminder1_franka_interface_LIB.so` 里有自注册符号：
   ```bash
   nm install/minder1_franka_interface/lib/libminder1_franka_interface_LIB.so 2>/dev/null | grep BiTeleopRegistrar
   ```

### 7.2 检查通道是否通

```bash
# 列所有 bi_tele 相关 topic
ros2 topic list | grep bi_teleoperation

# 看某个出站 topic 是否有数据
ros2 topic hz /left_leader_arm/control_interface/bi_teleoperation/self_pose

# 直接看 follower 实际生效的 K
ros2 topic echo /left_arm/control_interface/bi_teleoperation/upper_state_K
```

### 7.3 K/D 外部覆盖是否生效（数据记录）

启动时 record 文件夹 `~/record/minder1/bi_tele_<timestamp>/` 下会有：
- `<arm>_bitele_applied_K`：每行 [int flag, K_x, K_y, K_z, K_rx, K_ry, K_rz]，flag=1 表示本周期写了外部 K，0 表示用了默认算法值
- `<arm>_bitele_applied_D`：同理

把 flag 全是 1 当作"外部覆盖在持续生效"的证据。

### 7.4 算法选择（**踩坑预警**）

| 算法 (`variable_impedance_type`) | 是否消费 `external_target_wrench_` 作为期望力 | 适用 |
|---|---|---|
| `tele_leader_constant` | ❌ **不会** | 不要给 leader 用！会让力反馈失效 |
| `high_constant` | ✅ 是 | **leader 推荐** |
| `adaptive` | ✅ 是 | 进阶 |
| `tele_follower_constant` | 走 `KDForce`，使用 `K_/D_` | **follower 推荐** |
| `constant` / `free_drag` | ❌ 不消费外部 wrench | 调试/拖动模式 |

### 7.5 stale 值行为（设计约定）

一旦某通道收到过任何一帧消息，`has_data` 永远为 `true`。如果对端死掉：
- 位姿：follower 保持在最后命令位置（**安全**）
- K/D：保持最后值（不会突然变 0 或无穷）

如果想要"对端断线后自动回退到默认参数"，需要在 IO 里加 freshness 超时——目前未实现，按需扩展。

### 7.6 不要同时手动发 legacy topic

`ImpedanceInterface` 自身还订阅着旧的 `~/external_pose_commands` / `~/tcp_cmd_wrench` / `~/tcp_cmd_velocity`（兼容原 teleoperation）。在本 launch 里 `msg_helper` 没启动，**没人**发到这些 topic，所以无副作用。但调试时**不要**用 `ros2 topic pub` 手动往那几个老 topic 发，否则会和我们的 IO 同时写 `external_target_*_`，形成跨线程数据竞争（6-vec 撕裂写，不会崩，但控制力会抖一下）。

### 7.7 与现有 `teleoperation` 实验并存

```bash
# 跑旧的
ros2 launch minder1_bringup impedance_teleoperation_control.launch.py

# 跑新的
ros2 launch minder1_bringup impedance_bi_teleoperation_control.launch.py
```

两者用同一份代码库、不同的 launch 和 `experiment_type`。可以放心切换，不会互相破坏。

---

## 8. 调参建议（首次上硬件）

1. **先单臂干跑**：在 launch 里只保留 left_arm（follower），手动从 PC 发 `peer_pose` 给它，看跟随是否平稳。
2. **K_tele 从小往大调**：初始 `stiffness_tcp: [200, 200, 200, 15, 15, 15]` 比较温和，跟随顺手再加。
3. **D_tele 配合 K 调**：`damping_tcp ≈ 2 * sqrt(K * inertia)` 是临界阻尼，一般取 0.7~1.0 倍。
4. **inertia_tcp**：follower 推荐 `[1, 1, 1, 0.1, 0.1, 0.1]`，leader 推荐 `[8, 8, 8, 0.5, 0.5, 0.5]`（leader 更重一些感觉更稳定）。
5. **力反馈强度**：`HIGH_CONSTANT` 分支里 leader 直接用 `external_target_wrench_` 作为命令力，**没有缩放**。如果觉得力反馈过强，可以在 Python 端发送之前先乘一个 0.3~0.6 的缩放因子，或者修改 `computeImpedanceForce()`（新增一个 launch 参数 `force_feedback_gain`）。
6. **观察 record**：跑完一段，用 `~/record/minder1/bi_tele_<ts>/*_bitele_data` 看位置/力曲线，确认有跟随、有反馈。

---

## 9. FAQ

**Q: 我要让上层 Python 同时控制 K 和 D，怎么配？**
A: 在 launch 里把 follower 的 `apply.stiffness` 切成 `python_stiffness`，把 leader 的 `apply.damping` 切成 `python_damping`，然后 Python 各自发布到对应 `/python_cmd/.../stiffness` 和 `/python_cmd/.../damping`。

**Q: 如果某个 inbound 通道我暂时不想用，怎么禁用？**
A: 两种办法：(1) 在 launch 里把对应 `apply.*` 设成空字符串 `""`，IO 还在订阅但不应用；(2) 直接把那个 channel 从 `inbound_channels` 列表里删掉，连订阅都不创建。

**Q: 一个 arm node 能不能既当 leader 又当 follower？**
A: 当前实验设计是每个 node 单角色。但 `BiTeleoperationIO` 本身不区分 leader / follower——`role` 字段只是信息性 tag。所以理论上可以同一个 node 同时配 leader 的 outbound 和 follower 的 inbound + apply，需要时改 launch 即可。

**Q: 怎么让两条机械臂跑不同的 K_tele？**
A: 左右两组在 launch 里是独立的 4 个 node block，各自的 `stiffness_tcp` 字段独立，互不影响。

**Q: 为什么 leader 选 `high_constant` 而不是 `tele_leader_constant`？**
A: 见 §7.4——`tele_leader_constant` 分支不会把 `external_target_wrench_` 转成命令力，力反馈会失效。`high_constant` 是当前实现里 leader 能正确接收力反馈的算法。

---

## 10. 进一步阅读

- 实施方案与设计权衡：`~/.claude/plans/purring-prancing-rabbit.md`
- 原始 teleoperation 流程：`minder1_franka_interface/src/exp_interface/teleoperation_experiment.cpp`
- 阻抗算法接口：`minder1_franka_interface/include/imp/variable_imp.h`
- 实验工厂注册机制：`minder1_franka_interface/src/exp_interface/experiment_factory.cpp`
