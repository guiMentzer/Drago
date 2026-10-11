# Drago ESP32 Firmware (micro-ROS)

This directory contains the embedded firmware for the **Drago** robotic arm, powered by an **ESP32 DevKit v1** and managed via **PlatformIO**.

---

## Overview

The firmware implements a **micro-ROS** node running on the ESP32. It communicates with the host computer (running the ROS 2 micro-ROS agent) over high-speed serial at **921600 baud**.

### Key Features
- **micro-ROS on FreeRTOS/Arduino**: Native ROS 2 client for embedded microcontrollers targeting ROS 2 **Jazzy**.
- **PCA9685 I²C Servo Control**: 12-bit PWM generation at 50 Hz for smooth, jitter-free joint actuation.
- **Calibrated Kinematic Mapping**: Translates ROS radians/meters into hardware-specific PWM pulse ticks, incorporating physical angle limits and motor inversions.
- **OLED UI (SSD1306 / U8g2)**: Real-time graphical display showing connection status, joint coordinates, and diagnostic status.

---

## Hardware Pinout & Wiring

| ESP32 Pin | Peripheral / Device | Function |
|---|---|---|
| `GPIO 21` (SDA) | PCA9685 & SSD1306 | I²C Data line |
| `GPIO 22` (SCL) | PCA9685 & SSD1306 | I²C Clock line |
| `GPIO 2` | Builtin LED | micro-ROS connection heartbeat indicator |
| `GND` | Common Ground | Ground reference |
| `5V / VIN` | Logic VCC | ESP32 logic power |
| **External 5V/6V PSU** | PCA9685 V+ | **Mandatory** external power supply for servos (do not power servos directly from ESP32!) |

---

## Joint Calibration Table

The firmware maps logical joint positions (radians / meters) to 12-bit PCA9685 pulse values (50 Hz):

| Channel | Joint Name | Range (ROS 2) | Calibrated Pulse Range | Description |
|---|---|---|---|---|
| 0 | `Waist_joint` | `[-1.5708, 1.5708] rad` | `126 -> 633` | Base yaw rotation |
| 1 | `Shoulder_joint` | `[-1.3100, 2.5000] rad` | `573 -> 66` (Inverted) | Shoulder pitch |
| 2 | `Elbow_joint` | `[-4.0000, 0.1200] rad` | `102 -> 614` | Elbow pitch |
| 3 | `Wrist_1_joint` | `[-1.5708, 1.5708] rad` | `133 -> 553` | Wrist roll |
| 4 | `Wrist_2_joint` | `[-1.5708, 1.5708] rad` | `112 -> 573` | Wrist pitch |
| 5 | `Effector_joint` | `[-1.5708, 1.5708] rad` | `123 -> 593` | End-effector yaw |
| 6 | Gripper | `[0.0000, 0.0090] m` | `150 -> 400` | Parallel gripper stroke |

---

## Directory Structure

```text
firmware/
├── include/
│   └── images.h        # Monochrome OLED bitmaps and custom icons
├── src/
│   └── main.cpp        # micro-ROS node, executor, servo driver, and OLED rendering
├── platformio.ini       # PlatformIO build configuration & library dependencies
└── README.md
```

---

## Building and Flashing

### 1. Prerequisites
Install [PlatformIO Core](https://docs.platformio.org/en/latest/core/index.html) or the PlatformIO VS Code extension.

### 2. Connect the Board
Plug the ESP32 into your computer via USB (e.g., `/dev/ttyUSB0`). Ensure your user has dialout permissions:
```bash
sudo usermod -aG dialout $USER
```

### 3. Build & Upload
From within the `firmware/` directory:

```bash
# Compile firmware
pio run

# Upload to the ESP32
pio run -t upload --upload-port /dev/ttyUSB0

# Open serial monitor (optional, close before starting micro-ROS agent)
pio device monitor -b 921600
```

---

## Interfacing with ROS 2

Once flashed, start the micro-ROS Agent on your host machine or development container:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
```

Upon connection, the ESP32 will register its ROS 2 node and topics with the ROS 2 graph. You can verify this by running:
```bash
ros2 node list
ros2 topic list
```
