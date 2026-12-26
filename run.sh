#!/usr/bin/env bash
# Starts the robot (and the viewer, if it was built) until Ctrl+C, from launch/robot.launch:
# a program that crashes or hangs is restarted.
cd "$(dirname "$0")" || exit 1
ihrs="${IHRS:-.deps/install/bin/ihrs}"
command -v "$ihrs" >/dev/null || ihrs=ihrs
exec "$ihrs" launch launch/robot.launch "$@"
