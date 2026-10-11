# drago_moveit_pkg

The `drago_moveit_pkg` package provides the motion planning, collision avoidance, and trajectory execution configuration for the **Drago** arm using **MoveIt 2** and **ros2_control**.

---

## Contents

- `config/`:
  - `Drago.srdf`: Semantic Robot Description Format defining planning groups (`Drago` arm group and `Gripper` end-effector), named poses (e.g. `ready`, `home`), and disabled collision pairs.
  - `Drago.urdf.xacro` & `Drago.ros2_control.xacro`: Integration with `ros2_control` hardware interfaces.
  - `kinematics.yaml`: Solvers configuration (KDL / TRAC-IK).
  - `joint_limits.yaml` & `pilz_cartesian_limits.yaml`: Velocity, acceleration, and jerk boundaries.
  - `moveit_controllers.yaml` & `ros2_controllers.yaml`: Trajectory controller mappings (`FollowJointTrajectory`).
  - `moveit.rviz`: RViz2 layout pre-configured with the MotionPlanning display.
- `launch/`:
  - `demo.launch.py`: Complete simulation demo (brings up fake hardware, MoveGroup, and RViz2).
  - `move_group.launch.py`: MoveGroup execution node.
  - `moveit_rviz.launch.py`: RViz visualization with MoveIt plugin.
  - `task.launch.py`: Launch pipeline configured for MoveIt Task Constructor.
  - `setup_assistant.launch.py`: Assistant to reconfigure or update MoveIt parameters.
- `src/`:
  - `calibration_node.cpp`: Interactive CLI node for physical hardware calibration and testing.

---

## Usage

### 1. Motion Planning Demo (Simulation)
To test trajectory planning, interactive markers, and obstacle avoidance in RViz:

```bash
ros2 launch drago_moveit_pkg demo.launch.py
```

### 2. Physical Hardware Calibration Node
The `calibration_node` provides an interactive terminal interface to test individual joint movements and calibrate physical angles safely:

```bash
ros2 run drago_moveit_pkg calibration_node
```

**Available CLI commands in calibration node:**
- `set <index> <angle_rad>`: Move joint by zero-based index (`0: Waist`, `1: Shoulder`, `2: Elbow`, `3: Wrist 1`, `4: Wrist 2`, `5: Effector`).
- `list`: Print the current positions of all joints in radians and degrees.
- `reset`: Command all joints back to `0.0 rad`.
- `quit` or `q`: Exit the calibration session cleanly.

### 3. Re-running MoveIt Setup Assistant
To regenerate or modify kinematic configurations:

```bash
ros2 launch drago_moveit_pkg setup_assistant.launch.py
```
