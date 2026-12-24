#!/usr/bin/env bash
# Starts the rover on the hills until Ctrl+C: sim3d, the terrain maps, the rock detector, the
# four planners, the arbiter, the controller, the collector and viewer3d (if built), driving
# its route around the ridge.
# MAP=truth ./run3d.sh     plans on the real heights instead of those its lidar saw
# VIEW=1 ./run3d.sh        opens sim3d's 3D window
# AUTO=1 ./run3d.sh        collects the rocks near the route by itself (else on /collect)
# ROCKS=truth ./run3d.sh   knows the rocks from the simulator, not its lidar (default: as MAP)
cd "$(dirname "$0")/build" || exit 1
map="${MAP:-sensors}"
[[ "$map" == truth || "$map" == sensors ]] || { echo "MAP must be truth or sensors"; exit 2; }
rocks="${ROCKS:-$map}"
[[ "$rocks" == truth || "$rocks" == sensors ]] || { echo "ROCKS must be truth or sensors"; exit 2; }
[ -x sim3d ] || { echo "sim3d was not built (MuJoCo missing: scripts/get_mujoco.sh)"; exit 1; }
trap 'kill $(jobs -p) 2>/dev/null; wait' EXIT
./sim3d ${VIEW:+--view} &
sleep 0.5 # sim3d creates /odom and /pose3d first
./elevation_mapper & # even on MAP=truth: viewer3d shows what the lidar saw
./terrain_map --source "$map" &
./rock_detector --source "$rocks" &
./mux &
./controller --3d &
./planner --3d &
./arbiter &
./collector ${AUTO:+--auto} &
[ -x viewer3d ] && ./viewer3d --map "$map" &
for algo in astar prm rrt rrtstar; do
  ./path_planner "$algo" --3d &
done
wait
