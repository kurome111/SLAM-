#!/usr/bin/env bash
set -eo pipefail
ulimit -c 0
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CH13_PROJECT="$project_dir"
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/ch13-matplotlib-${UID}}"
if [[ -r /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ -r "$project_dir/ros2_install/setup.bash" ]]; then source "$project_dir/ros2_install/setup.bash"; fi
exec python3 "$project_dir/tools/euroc_suite.py" "$@"
