# Hardware & Mechanical Design

This directory contains all computer-aided design (CAD) files, 3D printable models, and mechanical specifications for the **Drago** 6-DOF robotic arm with gripper.

---

## Directory Overview

```text
hardware/
├── cad/
│   ├── assemblies/
│   │   └── 01. Montagem final.SLDASM    # SolidWorks master assembly
│   └── parts/                          # SolidWorks native parts (.SLDPRT)
│       ├── 00. Servo Motor MG996R.SLDPRT
│       ├── 00. Servo Motor Micro 9g.SLDPRT
│       ├── 01. base_link.SLDPRT
│       ├── 02. Anel Waist_link.SLDPRT
│       ├── 03. Waist_link.SLDPRT
│       ├── 04. Anel Shoulder_link.SLDPRT
│       ├── 05. Shoulder_link.SLDPRT
│       ├── 06. Anel Elbow_link.SLDPRT
│       ├── 07. Elbow_link.SLDPRT
│       ├── 08. Wrist_link_1.SLDPRT
│       ├── 09. Wrist_link_2.SLDPRT
│       └── 10. Effector_link.SLDPRT
└── step/                               # Neutral STEP interchange files
    ├── 00_servo_motor_mg996r.step
    ├── 00_servo_motor_micro_9g.step
    ├── 01_base_link.step
    ├── 02_waist_ring.step
    ├── 03_waist_link.step
    ├── 04_shoulder_ring.step
    ├── 05_shoulder_link.step
    ├── 06_elbow_ring.step
    ├── 07_elbow_link.step
    ├── 08_wrist_link_1.step
    ├── 09_wrist_link_2.step
    └── 10_effector_link.step
```

---

## Bill of Materials (Actuators & Electronics)

| Joint / Component | Motor / Model | Specs | Quantity |
|---|---|---|---|
| Waist (Joint 0) | TowerPro MG996R | 180° Metal Gear Servo (~10 kg·cm) | 1 |
| Shoulder (Joint 1) | TowerPro MG996R | 180° Metal Gear Servo (~10 kg·cm) | 1 |
| Elbow (Joint 2) | TowerPro MG996R | 180° Metal Gear Servo (~10 kg·cm) | 1 |
| Wrist Roll (Joint 3) | Micro Servo SG90 / 9g | 180° Micro Servo (~1.8 kg·cm) | 1 |
| Wrist Pitch (Joint 4) | Micro Servo SG90 / 9g | 180° Micro Servo (~1.8 kg·cm) | 1 |
| Wrist Yaw (Joint 5) | Micro Servo SG90 / 9g | 180° Micro Servo (~1.8 kg·cm) | 1 |
| Gripper / Claw | Micro Servo SG90 / 9g | Micro Servo | 1 |
| Servo Driver | PCA9685 | 16-Channel 12-bit PWM I²C Driver | 1 |
| Microcontroller | ESP32 DevKit v1 | 240 MHz Dual-Core, micro-ROS support | 1 |
| Display | SSD1306 OLED (128x64) | I²C Monochrome Display | 1 |

---

## 3D Printing Recommendations

- **Material**: PETG or ABS recommended for mechanical arms to handle torsional stress and motor heat; PLA+ can be used for prototyping.
- **Infill**: 30% to 50% (Gyroid or Grid) for structural links (`base_link`, `waist_link`, `shoulder_link`, `elbow_link`).
- **Walls / Perimeters**: At least 4 perimeters for structural screw holes and bearing mounts.
- **Layer Height**: 0.20 mm standard.
- **Fasteners**: Standard M3 and M2.5 screws and lock nuts.

---

## Working with the CAD Models

- **SolidWorks**: Open `hardware/cad/assemblies/01. Montagem final.SLDASM`. If SolidWorks prompts to resolve component paths, direct it to the `hardware/cad/parts/` directory.
- **Universal CAD (Fusion 360, FreeCAD, Onshape)**: Import the neutral `.step` files located in `hardware/step/`.
- **Simulation Meshes**: The STL files configured for ROS 2 URDF visualization and collision checking are located in `ros2/drago_description_pkg/meshes/`.
