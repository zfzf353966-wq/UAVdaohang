#!/usr/bin/env bash
# System ROS and private copies of the existing project's compatible DDS dependencies.
NAV_PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAV_HAD_NOUNSET=0
case "$-" in *u*) NAV_HAD_NOUNSET=1; set +u ;; esac
source /opt/ros/humble/setup.bash
if [[ "$NAV_HAD_NOUNSET" == 1 ]]; then set -u; fi
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$NAV_PROJECT_DIR/src:$NAV_PROJECT_DIR/.deps/px4_msgs/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$NAV_PROJECT_DIR/.deps/px4_msgs/lib:$NAV_PROJECT_DIR/.deps/xrce_agent/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export AMENT_PREFIX_PATH="$NAV_PROJECT_DIR/.deps/px4_msgs${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
export MPLCONFIGDIR="$NAV_PROJECT_DIR/outputs/.matplotlib"
unset NAV_HAD_NOUNSET NAV_PROJECT_DIR
