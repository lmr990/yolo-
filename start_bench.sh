#!/bin/bash
# One-click bench start: ZED Mini + YOLO + cone mapper + urinay + bench_viz GUI.
# Do NOT use `set -u`: ROS 2 setup.bash references optional unset variables.
set -eo pipefail

source /opt/ros/humble/setup.bash
export PATH=/usr/bin:$PATH
source /home/lmr/lmr/qutms_ws/install/setup.bash
source /home/lmr/lmr/bench_viz_ws/install/setup.bash

# Keep large temporary files off the 10 MB /tmp tmpfs if a rebuild is needed.
export TMPDIR="${TMPDIR:-/home/lmr/lmr/.build_tmp}"
export TEMP="$TMPDIR"
export TMP="$TMPDIR"

echo "Starting bench: ZED Mini -> YOLO -> cone_mapper -> urinay -> bench_viz GUI"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-<unset>} (keep identical on all machines)"
exec ros2 launch bench_viz bench_all.launch.py "$@"
