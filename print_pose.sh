#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source /home/ek/robospace/install/setup.bash

ros2 run mid360 mid360_global_pose_cli "$@"
