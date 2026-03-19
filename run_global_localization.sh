#!/usr/bin/env bash
set -eo pipefail

MAP_PATH="${1:-/tmp/mid360_fastlio_map.pcd}"
shift || true

source /opt/ros/humble/setup.bash
source /home/ek/robospace/install/setup.bash

ros2 launch mid360 mid360_global_localization.launch.py \
  map_path:="${MAP_PATH}" \
  scan_topic:=/world_cloud \
  odom_topic:=/lio_odom \
  "$@"
