#!/bin/bash
set -eo pipefail

svt_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$HOME/.local/state/svtrobo"
exec 9>"$HOME/.local/state/svtrobo/base.lock"
flock -n 9 || { echo "Another managed base session is running." >&2; exit 73; }

# Use this workspace only, without .bashrc, conda or old colcon parent overlays.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
source "$svt_workspace/install/local_setup.bash"
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
/usr/bin/python3 "$svt_workspace/scripts/base_preflight.py"
exec ros2 launch svtrobo_swerve manual_base.launch.py
