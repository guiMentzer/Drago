# Drago — 6-DOF Robotic Manipulator with Gripper

https://github.com/user-attachments/assets/34009592-8adb-4513-a7bd-33d4de80e65d

**Drago** is an open-source 6-DOF desktop robotic manipulator featuring an articulated parallel gripper, built with 3D-printed mechanics, driven by hobby servos via a PCA9685 PWM driver, and controlled by an **ESP32 running micro-ROS** integrated seamlessly into **ROS 2 Jazzy** and **MoveIt 2**.

---

## System Architecture

```text
               ┌────────────────────────────────────────────────────────┐
               │                     ROS 2 (Jazzy)                      │
               │                                                        │
               │  ┌───────────────────────┐  ┌───────────────────────┐  │
               │  │      MoveIt 2         │  │   MoveIt Task Const.  │  │
               │  │     (MoveGroup)       │  │      (drago_task)     │  │
               │  └───────────┬───────────┘  └───────────┬───────────┘  │
               │              │                          │              │
               │              └───────────┬──────────────┘              │
               │                          ▼                             │
               │               FollowJointTrajectory / /joint_states    │
               │                          │                             │
               │                          ▼                             │
               │              micro-ROS Agent (Serial)                  │
               └──────────────────────────┬─────────────────────────────┘
                                          │  USB Serial @ 921600 baud
                                          ▼
               ┌────────────────────────────────────────────────────────┐
               │                     ESP32 Firmware                     │
               │                                                        │
               │  • micro-ROS Node (/joint_states subscriber)           │
               │  • Kinematic Pulse Mapper (rad/m -> PWM counts)        │
               │  • I²C Communication (Wire)                            │
               │  • OLED Display UI (SSD1306 via U8g2)                  │
               └──────────────┬──────────────────────────┬──────────────┘
                              │ I²C                      │ I²C
                              ▼                          ▼
               ┌─────────────────────────────┐   ┌──────────────────────┐
               │     PCA9685 16-Ch PWM       │   │    SSD1306 128x64    │
               │                             │   │     OLED Display     │
               │  Ch 0: Waist (MG996R)       │   └──────────────────────┘
               │  Ch 1: Shoulder (MG996R)    │
               │  Ch 2: Elbow (MG996R)       │
               │  Ch 3: Wrist Roll (SG90)    │
               │  Ch 4: Wrist Pitch (SG90)   │
               │  Ch 5: Wrist Yaw (SG90)     │
               │  Ch 6: Gripper (SG90)       │
               └─────────────────────────────┘
```

---

## Repository Structure

```text
Drago/
├── docker/                      # Containerized ROS 2 Jazzy development environment
│   ├── Dockerfile
│   └── ros_entrypoint.sh
├── compose.yaml                 # Docker Compose configuration for instant setup
│
├── hardware/                    # Mechanical CAD & 3D models
│   ├── cad/
│   │   ├── assemblies/          # SolidWorks assemblies (.SLDASM)
│   │   └── parts/               # SolidWorks individual parts (.SLDPRT)
│   ├── step/                    # Neutral STEP CAD interchange files
│   └── README.md                # Bill of Materials & 3D printing guidelines
│
├── firmware/                    # ESP32 embedded firmware (PlatformIO)
│   ├── src/main.cpp             # micro-ROS client, PCA9685 servo driver, OLED UI
│   ├── include/images.h         # OLED monochrome graphics & custom icons
│   ├── platformio.ini           # PlatformIO project configuration
│   └── README.md                # Wiring, flashing, and calibration details
│
├── ros2/                        # ROS 2 Jazzy packages
│   ├── drago_description_pkg/   # URDF model, meshes (STL), and visualizer launch
│   ├── drago_moveit_pkg/        # MoveIt 2 configuration, SRDF, controllers, calibration
│   ├── drago_task_pkg/          # MoveIt Task Constructor (MTC) routines
│   └── README.md                # ROS 2 workspace build and launch guide
│
├── .gitignore                   # Comprehensive gitignore (ROS2, PlatformIO, CAD, OS)
└── README.md
```

---

## Mechanical Design & Prototypes

### Physical Robot & Gripper

<p align="center">
  <img width="580" alt="Current Prototype" src="https://github.com/user-attachments/assets/0215915b-2b29-4689-b322-f10d66b289b5" />
</p>

### Enclosure & OLED Display Interface

The head assembly includes a 128x64 monochrome OLED display providing real-time feedback on joint states and connection health. The interface was simulated and validated on [Wokwi](https://wokwi.com/projects/464991738746474497):

<p align="center">
  <img width="500" alt="Future Enclosure with OLED" src="https://github.com/user-attachments/assets/c52ee738-e658-4472-b467-857b11f53169" />
  <img width="400" alt="Wokwi OLED Simulation" src="https://github.com/user-attachments/assets/c3e07e82-85e9-4eec-9d79-2853cc5530a4" />
</p>

---

## Quickstart

### Option A: Using Docker (Recommended)

1. Build the development image:
   ```bash
   docker compose build
   ```

2. Enable local GUI forwarding (for RViz):
   ```bash
   xhost +local:root
   ```

3. Launch the container:
   ```bash
   docker compose run --rm drago-dev
   ```

4. Inside the container, build the workspace:
   ```bash
   colcon build --symlink-install --from-paths ros2
   source install/setup.bash
   ```

---

### Option B: Native Host (Ubuntu 24.04 + ROS 2 Jazzy)

Ensure you have ROS 2 Jazzy, MoveIt 2, and `ros-dev-tools` installed, then run:

```bash
# Resolve and install dependencies
rosdep install --from-paths ros2 --ignore-src -r -y

# Build
colcon build --symlink-install --from-paths ros2

# Source overlay
source install/setup.bash
```

---

## Flashing the ESP32 Firmware

From the `firmware/` directory (requires [PlatformIO](https://platformio.org/)):

```bash
cd firmware
pio run -t upload --upload-port /dev/ttyUSB0
```

---

## Running the Robot

### 1. Model Inspection (URDF & Joint State Sliders)
```bash
ros2 launch drago_description_pkg display.launch.xml
```

<p align="center">
  <img width="48%" alt="RViz Visualizer 1" src="https://github.com/user-attachments/assets/e38932b7-6d1e-4e97-ad76-c8f48fb75222" />
  <img width="48%" alt="RViz Visualizer 2" src="https://github.com/user-attachments/assets/b5553b8e-1732-4c55-ab12-f34992cdac7b" />
</p>

---

### 2. MoveIt 2 Motion Planning Demo
```bash
ros2 launch drago_moveit_pkg demo.launch.py
```

<p align="center">
  <img width="31%" alt="MoveIt Motion Planning 1" src="https://github.com/user-attachments/assets/a28a0694-7158-4d42-ba10-5523f84902f8" />
  <img width="31%" alt="MoveIt Motion Planning 2" src="https://github.com/user-attachments/assets/5d477ac8-0c83-4faa-907c-0b5ed3869ca3" />
  <img width="31%" alt="MoveIt Motion Planning 3" src="https://github.com/user-attachments/assets/4b941be4-577e-47d7-bb26-47e960e1846b" />
</p>

---

### 3. Connect Physical Hardware (micro-ROS Agent)
Start the profiled micro-ROS Agent sidecar service from the host to communicate with the ESP32:

```bash
# USB Serial (/dev/ttyUSB0 @ 921600)
docker compose --profile serial up -d micro-ros-agent-serial

# Or Wi-Fi UDPv4 (port 8888)
docker compose --profile udp up -d micro-ros-agent-udp
```

---

### 4. Hardware Calibration Tool
Run the interactive calibration CLI node to command individual joint angles in radians:

```bash
ros2 run drago_moveit_pkg calibration_node
```

Type `list`, `set <joint_idx> <rad>`, or `reset` in the terminal to calibrate each servo.

---

### 5. High-Level Manipulation Tasks (MTC)
Run automated Cartesian and joint task routines:

```bash
ros2 run drago_task_pkg task_example
```
