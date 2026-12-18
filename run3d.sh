#!/usr/bin/env bash
# Starts the rover on the hills until Ctrl+C: sim3d, the terrain map, the four planners,
# the arbiter and the controller, driving its route around the ridge.
# MAP=truth ./run3d.sh     plans on the real heights instead of those its lidar saw
# VIEW=1 ./run3d.sh        opens sim3d's 3D window
cd "$(dirname "$0")/build" || exit 1
map="${MAP:-sensors}"
[[ "$map" == truth || "$map" == sensors ]] || { echo "MAP must be truth or sensors"; exit 2; }
[ -x sim3d ] || { echo "sim3d was not built (MuJoCo missing: scripts/get_mujoco.sh)"; exit 1; }
trap 'kill $(jobs -p) 2>/dev/null; wait' EXIT
./sim3d ${VIEW:+--view} &
sleep 0.5 # sim3d creates /odom and /pose3d first
[ "$map" == sensors ] && ./elevation_mapper &
./terrain_map --source "$map" &
./mux &
./controller --3d &
./planner --3d &
./arbiter &
for algo in astar prm rrt rrtstar; do
  ./path_planner "$algo" --3d &
done
wait
