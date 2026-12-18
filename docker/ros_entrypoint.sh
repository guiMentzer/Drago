#!/usr/bin/env bash
set -e

source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
[ -f /drago_ws/install/setup.bash ] && source /drago_ws/install/setup.bash
[ -f /workspace/install/setup.bash ] && source /workspace/install/setup.bash

exec "$@"
