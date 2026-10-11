# drago_description_pkg

The `drago_description_pkg` package contains the complete kinematic, visual, and collision description for the **Drago** robotic arm.

---

## Contents

- `urdf/drago.urdf`: The primary Unified Robot Description Format file defining links, joints, inertial properties, limits, and visual/collision geometries.
- `meshes/`: 3D STL mesh files representing each mechanical link:
  - `base_link.STL`
  - `Waist_link.STL`
  - `Shoulder_link.STL`
  - `Elbow_link.STL`
  - `Wrist_1_link.STL`
  - `Wrist_2_link.STL`
  - `Effector_link.STL`
  - `Gripper_link.STL`
  - `Right_Claw_link.STL`
  - `Left_Claw_link.STL`
- `config/`: RViz display configuration (`config_rviz.rviz`) and joint names definitions.
- `launch/`:
  - `display.launch.xml`: Launches `robot_state_publisher`, `joint_state_publisher_gui`, and `rviz2`.
  - `gazebo.launch.xml`: Launch configuration template for simulation.

---

## Kinematic Chain & Joint Definitions

```text
base_link
 └── Waist_joint (Revolute: [-1.57, 1.57] rad)
      └── Waist_link
           └── Shoulder_joint (Revolute: [-1.31, 2.50] rad)
                └── Shoulder_link
                     └── Elbow_joint (Revolute: [-4.00, 0.12] rad)
                          └── Elbow_link
                               └── Wrist_1_joint (Revolute: [-1.57, 1.57] rad)
                                    └── Wrist_1_link
                                         └── Wrist_2_joint (Revolute: [-1.57, 1.57] rad)
                                              └── Wrist_2_link
                                                   └── Effector_joint (Revolute: [-1.57, 1.57] rad)
                                                        └── Effector_link
                                                             └── Gripper_joint (Fixed)
                                                                  └── Gripper_link
                                                                       ├── Right_Claw_joint (Prismatic: [0, 0.025] m)
                                                                       └── Left_Claw_joint (Prismatic: [0, 0.025] m)
```

---

## Usage

### Model Inspection in RViz
Launch the interactive model viewer with joint state sliders:

```bash
ros2 launch drago_description_pkg display.launch.xml
```
