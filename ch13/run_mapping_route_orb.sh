#!/usr/bin/env bash
set -eo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ -r /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ -r "$project_dir/ros2_install/setup.bash" ]]; then
    source "$project_dir/ros2_install/setup.bash"
fi
if [[ "${1:-}" == --build ]]; then
    adapter="$project_dir/orb_adapter"
    cmake -S "$adapter" -B "$adapter/build" -DCMAKE_BUILD_TYPE=Release \
        "-DCMAKE_PREFIX_PATH=$HOME/.local;/opt/ros/humble" \
        "-DORB_SLAM3_ROOT=$project_dir/../3rdparty/ORB_SLAM3"
    cmake --build "$adapter/build" --parallel 1
    cmake --install "$adapter/build" --prefix "$adapter/install"
    shift
    if [[ $# -eq 0 ]]; then exit 0; fi
fi
exec /usr/bin/python3 -s -B "$project_dir/tools/orb_mapping_route.py" "$@"
