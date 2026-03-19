#!/usr/bin/env bash
set -eo pipefail

export PATH="/usr/bin:/bin:${PATH}"
source /opt/ros/humble/setup.bash

colcon build \
  --cmake-clean-cache \
  --cmake-args \
  -DROS_EDITION=ROS2 \
  -DHUMBLE_ROS=humble \
  -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  "$@"
