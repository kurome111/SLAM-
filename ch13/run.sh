#!/usr/bin/env bash
# Unified source-tree entry; keep ROS setup out of Python helper modules.
set -eo pipefail
ch13_project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CH13_PROJECT="$ch13_project"
if [[ -r /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ -r "$ch13_project/ros2_install/setup.bash" ]]; then source "$ch13_project/ros2_install/setup.bash"; fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/ch13-matplotlib-${UID}}"
export PYTHONDONTWRITEBYTECODE=1
exec python3 "$ch13_project/tools/run_project.py" "$@"
