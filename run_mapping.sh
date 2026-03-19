#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /home/ek/robospace/install/setup.bash

ros2 launch mid360 mid360_fastlio.launch.py "$@"
