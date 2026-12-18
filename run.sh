#!/usr/bin/env bash
# Starts the robot (and the viewer, if it was built) until Ctrl+C.
cd "$(dirname "$0")/build" || exit 1
trap 'kill $(jobs -p) 2>/dev/null; wait' EXIT
for program in sim mux controller planner mapper viewer; do
  [ -x "$program" ] && ./"$program" &
done
wait
