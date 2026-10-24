# syntax=docker/dockerfile:1
FROM ubuntu:24.04

ARG ROS_DISTRO=jazzy
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=${ROS_DISTRO} \
    ROS_DOMAIN_ID=0 \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Install ROS from the official ROS 2 apt repository.  Keep apt lists out of
# layers so package-index changes do not unnecessarily inflate the image.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ca-certificates curl gnupg2 locales lsb-release \
    && locale-gen en_US.UTF-8 \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo ${UBUNTU_CODENAME}) main" \
       > /etc/apt/sources.list.d/ros2.list \
    && apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-desktop \
      ros-${ROS_DISTRO}-moveit \
      ros-${ROS_DISTRO}-moveit-task-constructor-core \
      ros-${ROS_DISTRO}-moveit-task-constructor-visualization \
      ros-${ROS_DISTRO}-moveit-task-constructor-capabilities \
      ros-${ROS_DISTRO}-ros2-control \
      ros-${ROS_DISTRO}-ros2-controllers \
      ros-${ROS_DISTRO}-joint-state-publisher \
      ros-${ROS_DISTRO}-joint-state-publisher-gui \
      ros-${ROS_DISTRO}-robot-state-publisher \
      ros-dev-tools \
      build-essential cmake git \
      python3-pip python3-serial \
      platformio udev usbutils \
      nano \
    && rm -rf /var/lib/apt/lists/*

# rosdep is used for both the checked-out micro-ROS agent and this workspace.
RUN rosdep init || true

# Import micro-ROS from the declared/reviewable vcs manifest, rather than relying
# on an unversioned package installed as a side effect of another dependency.
COPY docker/dependencies.repos /tmp/dependencies.repos
RUN mkdir -p /opt/ros_deps/src \
    && vcs import /opt/ros_deps/src < /tmp/dependencies.repos \
    && rosdep update \
    && apt-get update \
    && rosdep install --from-paths /opt/ros_deps/src --ignore-src -r -y \
    && rm -rf /var/lib/apt/lists/* \
    && source /opt/ros/jazzy/setup.bash \
    && colcon build --merge-install \
         --base-paths /opt/ros_deps/src \
         --build-base /opt/ros_deps/build \
         --install-base /opt/ros_deps/install \
         --cmake-args -DCMAKE_BUILD_TYPE=Release
         

# The development workspace is deliberately not copied into the image. Compose
# bind-mounts the host repository here, so builds and source changes stay there.
WORKDIR /drago_ws
         
# Builds the micro-ROS agent
RUN source /opt/ros_deps/install/setup.bash \
    && ros2 run micro_ros_setup create_agent_ws.sh \
    && ros2 run micro_ros_setup build_agent.sh  \
    && source install/setup.bash 

# Add ROS environment setup for interactive shells
RUN echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc \
    && echo "source install/setup.bash" >> ~/.bashrc

RUN cat << 'EOF' >> ~/.bashrc

echo "========================================================="
echo "Drago Development Container "
echo "------------------------------------------------------------------------"
echo "For developing, remember to build the source code inside the workspace:"
echo "--> colcon build --symlink-install --base-paths src --packages-ignore micro_ros_msgs "
echo "--> source install/setup.bash"
echo "------------------------------------------------------------------------"
echo "To run the micro-ROS agent, use the following command:"
echo "ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600"
echo "========================================================="
EOF

COPY --chmod=755 docker/ros_entrypoint.sh /ros_entrypoint.sh
ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["bash"]
