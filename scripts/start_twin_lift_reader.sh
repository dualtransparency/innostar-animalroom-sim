#!/bin/bash
set -eo pipefail
svt_workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1 PYTHONNOUSERSITE=1
exec /usr/bin/python3 "$svt_workspace/scripts/digital_twin_lift_reader.py" --duration-s 0 "$@"
