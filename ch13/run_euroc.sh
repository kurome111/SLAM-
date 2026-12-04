#!/usr/bin/env bash
# Convenience entry: a terminal command creates the three requested animations.
set -eo pipefail
ch13_project="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
sequence=all
if (( $# )) && [[ "$1" != --* && "$1" != -h ]]; then sequence="$1"; shift; fi
exec "$ch13_project/run.sh" euroc "$sequence" --video "$@"
