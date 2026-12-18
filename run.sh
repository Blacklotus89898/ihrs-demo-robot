#!/usr/bin/env bash
# Starts the robot (and the viewer, if it was built) until Ctrl+C.
# SKIP="arbiter viewer" ./run.sh   leaves those programs out (watch.sh runs the arbiter itself).
cd "$(dirname "$0")/build" || exit 1
trap 'kill $(jobs -p) 2>/dev/null; wait' EXIT
for program in sim mux controller planner mapper arbiter viewer; do
  [[ " ${SKIP:-} " == *" $program "* ]] && continue
  [ -x "$program" ] && ./"$program" &
done
for algo in astar prm rrt rrtstar; do
  ./path_planner "$algo" &
done
wait
