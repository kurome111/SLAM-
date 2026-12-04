#!/usr/bin/env bash
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -r /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ -r "$project_dir/ros2_install/setup.bash" ]]; then
    source "$project_dir/ros2_install/setup.bash"
fi
exec /usr/bin/python3 -s -B "$project_dir/tools/mapping_route.py" "$@"
