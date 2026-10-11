# drago_task_pkg

The `drago_task_pkg` package implements high-level manipulation tasks for the **Drago** arm using the **MoveIt Task Constructor (MTC)**.

---

## Contents

- `src/task_example.cpp`:
  - A structured manipulation sequence using MTC.
  - Demonstrates staged joint moves, Cartesian tool translation, and rotation stages.
- `src/stages_example.cpp`:
  - An example showcasing comprehensive MTC stage capabilities:
    1. `CurrentState`: Captures robot starting position.
    2. `MoveTo`: Moves the arm to named or explicit joint poses.
    3. `MoveRelative (Cartesian)`: Linear end-effector translations.
    4. `MoveRelative (Rotation)`: Rotations about an end-effector axis.
    5. `Connect`: Links disjoint stages with an OMPL/Pipeline planner.
    6. `ModifyPlanningScene`: Attaches and detaches collision objects.
    7. `GenerateGraspPose`: Synthesizes pick candidates around objects.
    8. `ComputeIK`: Resolves inverse kinematics for target Cartesian transforms.

---

## Usage

### 1. Launch the MoveGroup and RViz Environment
First, start MoveGroup and the visualization pipeline:

```bash
ros2 launch drago_moveit_pkg demo.launch.py
```

### 2. Run the Task Nodes
In a second terminal (or container shell):

```bash
# Run the task example
ros2 run drago_task_pkg task_example

# Or run the multi-stage demonstration
ros2 run drago_task_pkg stages_example
```
