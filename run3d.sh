#!/usr/bin/env bash
# Starts the rover on the hills until Ctrl+C, from launch/rover3d.launch: sim3d, the terrain
# maps, the rock detector, the four planners, the arbiter, the controller, the collector and
# viewer3d (if built), driving its route around the ridge. A program that crashes or hangs is
# restarted.
# MAP=truth ./run3d.sh     plans on the real heights instead of those its lidar saw
# VIEW=1 ./run3d.sh        opens sim3d's 3D window
# AUTO=1 ./run3d.sh        collects the rocks near the route by itself (else on /collect)
# ROCKS=truth ./run3d.sh   knows the rocks from the simulator, not its lidar (default: as MAP)
# SEED=7 ./run3d.sh        drives on the world drawn from seed 7 (default 0, the demo's)
# MISSION=missions/tour.mission ./run3d.sh   works through a mission instead of the route
cd "$(dirname "$0")" || exit 1
values=()
for name in MAP ROCKS; do
  value="${!name:-}"
  [[ -z "$value" || "$value" == truth || "$value" == sensors ]] ||
    { echo "$name must be truth or sensors"; exit 2; }
  [ -n "$value" ] && values+=("${name,,}=$value")
done
if [ -n "${SEED:-}" ]; then
  [[ "$SEED" =~ ^[0-9]+$ ]] || { echo "SEED must be a number"; exit 2; }
  values+=("seed=$SEED")
fi
[ -n "${VIEW:-}" ] && values+=(view=--view)
[ -n "${AUTO:-}" ] && values+=(auto=--auto)
if [ -n "${MISSION:-}" ]; then
  # relative to where run3d.sh was run from
  mission="$(cd "$OLDPWD" && realpath -e "$MISSION" 2>/dev/null)" ||
    { echo "MISSION: no file $MISSION"; exit 2; }
  values+=("goals=mission $mission")
fi
[ -x build/sim3d ] || { echo "sim3d was not built (MuJoCo missing: scripts/get_mujoco.sh)"; exit 1; }
ihrs="${IHRS:-.deps/install/bin/ihrs}"
command -v "$ihrs" >/dev/null || ihrs=ihrs
exec "$ihrs" launch launch/rover3d.launch "${values[@]}" "$@"
