#!/usr/bin/env bash
set -euo pipefail
project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export CH13_PROJECT="$project_dir"
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OPENCV_FOR_THREADS_NUM=1
export MPLCONFIGDIR="${MPLCONFIGDIR:-/tmp/ch13-matplotlib-${UID}}"
exec python3 "$project_dir/tools/depth_model_compare.py" "$@"
