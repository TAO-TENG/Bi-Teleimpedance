# minder1_franka_interface

## Install

### Dependencies

#### Swift (i.e., Ruckig)

Refer [Swift/README.md](../../swift/README.md)

#### Drake

Install [Drake](https://drake.mit.edu/) following the official
guideline: https://drake.mit.edu/apt.html#stable-releases.
The version used in this project is 1.33.0.

#### Misc

```shell
sudo apt-get install libsdl2-ttf-dev libsdl2-mixer-dev
```

## Param Identification

### Friction

We use the Coulomb and viscous friction model:

τ_friction = τ_coulomb ⋅ sign(𝜃˙) + 𝑏⋅ 𝜃˙ τ_friction

Where:

- τ_friction is the friction torque.
- τ_coulomb is the Coulomb friction torque.
- b is the viscous friction coefficient.
- θ˙ is the joint velocity.

To identify the friction parameters (τ_coulomb and b), perform experiments where you control the robot at various
constant velocities and measure the required torque. Use these measurements to fit the parameters.

```shell
ros2 launch minder1_bringup dual_arm_franka_interface.launch.py
```

```shell
ros2 bag record /joint_states
```

```shell
ros2 run minder1_franka_interface minder1_franka_identification
```

```shell
ros2 run plotjuggler plotjuggler
```

## Debugging

### Leader Follower Debugger

```shell
ros2 launch minder1_franka_interface leader_follower_debugger.launch.py 
```

This test evaluates the leader-follower setup using two FR3 robotic arms.

#### Prerequisites

- Ensure both arms are in controllable mode (green light).

#### Configuration

- **Left Arm**: Follower (Joint Position Controlled)
- **Right Arm**: Leader (Joint Torque Controlled)

#### Operation

- Drag the right arm to control the left arm's movement.
- The left arm mimics the right arm's joint positions.
- Simulated external force on the left arm is felt through the right arm.
