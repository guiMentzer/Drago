# Docker Development Environment

This directory provides the containerized development environment for the **Drago** robotic arm. It includes **Ubuntu 24.04 LTS**, **ROS 2 Jazzy Jalisco**, **MoveIt 2**, **MoveIt Task Constructor (MTC)**, **ros2_control**, and the **micro-ROS Agent**.

---

## Features

- **ROS 2 Jazzy Desktop**: Pre-configured with official ROS 2 Jazzy packages.
- **MoveIt 2 & MTC**: Complete planning frameworks and visualization plugins.
- **micro-ROS Agent**: Provided via official `microros/micro-ros-agent:jazzy` Compose sidecar services (`serial` and `udp` profiles).
- **GUI Forwarding**: Supports RViz2 and MoveIt Setup Assistant over X11 and Wayland.
- **Hardware Access**: Host networking, IPC shared-memory transport, and dialout permissions for USB-to-serial communication (`/dev/ttyUSB0`).
- **Host Workspace Bind-Mount**: The repository is mounted directly into `/drago_ws`, so your build artifacts (`build/`, `install/`) and code edits persist on your host machine.

---

## File Structure

- `Dockerfile`: Recipe installing system tools, ROS 2 Jazzy desktop, MoveIt packages, and development dependencies.
- `ros_entrypoint.sh`: Entrypoint script sourcing the ROS 2 environment and workspace overlays.
- `.dockerignore`: Prevents local build directories and caches from bloating the Docker build context.

---

## Usage

### 1. Build the Docker Image

From the root of the repository:

```bash
docker compose build
```

### 2. Allow GUI Forwarding (Host)

If running under X11:
```bash
xhost +local:root
```

### 3. Start an Interactive Container

```bash
docker compose run --rm drago-dev
```

If you need to connect your ESP32 board over USB:
1. Ensure the board is plugged in (e.g., `/dev/ttyUSB0`).
2. Uncomment the `devices` section in `compose.yaml`:
   ```yaml
   devices:
     - /dev/ttyUSB0:/dev/ttyUSB0
   ```
3. Start the container as above.

### 4. Building Packages inside the Container

Once inside `/drago_ws`:

```bash
# Update dependencies if new packages were declared
rosdep install --from-paths ros2 --ignore-src -r -y

# Build the ROS 2 packages
colcon build --symlink-install --from-paths ros2

# Source the workspace overlay
source install/setup.bash
```

### 5. Running the micro-ROS Agent

Start the profiled sidecar service from the host:

```bash
# USB Serial (/dev/ttyUSB0 @ 921600)
docker compose --profile serial up -d micro-ros-agent-serial

# Or Wi-Fi UDPv4 (port 8888)
docker compose --profile udp up -d micro-ros-agent-udp
```
