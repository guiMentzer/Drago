# ROS 2 Packages for Drago

This directory contains the ROS 2 packages for the **Drago** manipulator arm, configured for **ROS 2 Jazzy Jalisco**.

---

## Package Overview

| Package | Purpose | Type |
|---|---|---|
| [`drago_description_pkg`](./drago_description_pkg/) | Robot URDF model, visual & collision STL meshes, RViz visualizer launch | Description / Kinematic Model |
| [`drago_moveit_pkg`](./drago_moveit_pkg/) | MoveIt 2 configuration, SRDF, kinematic solvers, controllers, calibration node | Motion Planning & Control |
| [`drago_task_pkg`](./drago_task_pkg/) | MoveIt Task Constructor (MTC) routines and complex stage planning pipelines | High-Level Task Planning |

---

## Building the Workspace

You can build these packages directly in your host environment (if ROS 2 Jazzy is installed) or inside the provided [Docker container](../docker/README.md).

From the root of the repository or your workspace directory:

```bash
# 1. Resolve package dependencies via rosdep
rosdep install --from-paths ros2 --ignore-src -r -y

# 2. Build with symlink-install for fast development
colcon build --symlink-install --from-paths ros2

# 3. Source the install setup file
source install/setup.bash
```

---

## Quickstart & Launching

### 1. Visualize Robot Model in RViz
Inspect kinematics and joint limits with the interactive GUI sliders:
```bash
ros2 launch drago_description_pkg display.launch.xml
```

### 2. MoveIt 2 Motion Planning Demo
Launch MoveGroup, RViz2 Motion Planning plugin, and simulated controllers:
```bash
ros2 launch drago_moveit_pkg demo.launch.py
```

### 3. Physical Joint Calibration Tool
Interactively set and verify physical joint angles against the real robot:
```bash
ros2 run drago_moveit_pkg calibration_node
```

### 4. MoveIt Task Constructor (MTC) Example
Execute automated multistage Cartesian trajectories:
```bash
ros2 run drago_task_pkg task_example
```
