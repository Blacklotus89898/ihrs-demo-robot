#!/usr/bin/env bash
# Plays a recording into the viewer, with the robot stopped.
# Usage: ./replay.sh <file> [ihrs bag play options, e.g. --rate 2 --loop]
# Record one while the robot runs:  ihrs bag record runs/lap.bag --for 30
set -euo pipefail
cd "$(dirname "$0")"
[ $# -ge 1 ] || { sed -n 2,4p "$0"; exit 2; }
export PATH="$PWD/.deps/install/bin:$PATH"
build/viewer & viewer=$!
trap 'kill $viewer 2>/dev/null; wait' EXIT
ihrs bag play "$@"
