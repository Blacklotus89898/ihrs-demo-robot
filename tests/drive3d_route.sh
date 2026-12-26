#!/usr/bin/env bash
# Lets the rover drive the first leg of its route on the hills, at 4 times real time, with
# the terrain map from the truth or from its lidar. Checks that it reaches the far side of
# the ridge by going around its end, never tilts 30 degrees, that rock_detector publishes the
# loose rocks (all 6 from the truth; at least 1 from the lidar: their places are
# test_rocks_sim's job), and that all programs (viewer3d too, without a screen, if it was
# built) exit cleanly.
# Usage: drive3d_route.sh <folder with the programs> truth|sensors
# SPEED=1 runs in real time (for slow builds such as sanitizers); LOGS=<folder> keeps the logs.
set -euo pipefail
bin="$1"
map="$2"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
source "$(dirname "$0")/ns.sh"
logs="${LOGS:-$(mktemp -d)}"
trap 'kill $(jobs -p) 2>/dev/null || true; [ -n "${LOGS:-}" ] || rm -rf "$logs"' EXIT

pids=()
start() { "$bin/$1" "${@:2}" >"$logs/$1${2:+_$2}.log" 2>&1 & pids+=($!); }
start sim3d
sleep 0.5
speed="${SPEED:-4}"
"$ihrs" topic pub "$(seg /sim_speed)" "$speed" --as f64 --count 1 >/dev/null
[ "$map" == sensors ] && start elevation_mapper
start terrain_map --source "$map"
start rock_detector --source "$map"
start mux
start controller --3d
start arbiter
for algo in astar prm rrt rrtstar; do start path_planner "$algo" --3d; done
start planner --3d
# The viewer too, without a screen: it must keep up and exit cleanly.
# SDL's dummy video driver draws in memory and loads no graphics library: the offscreen one
# loads EGL, which leaks under the sanitizers.
[ -x "$bin/viewer3d" ] && SDL_VIDEODRIVER=dummy SDL_RENDER_DRIVER=software start viewer3d --map "$map" "$logs/view.bmp"

pose() { "$ihrs" topic echo "$(seg /pose3d)" --as f64x7 --count 1 | tail -1; } # t x y z roll pitch yaw
max_y=-9
reached=0
for _ in $(seq 1 $((1200 / speed))); do # up to about 60 real s at x4, 240 at x1
  read -r t x y z roll pitch yaw <<<"$(pose)"
  if awk -v r="$roll" -v p="$pitch" 'BEGIN { exit !(r*r > 0.2742 || p*p > 0.2742) }'; then
    echo "tilted past 30 degrees at t=$t: roll $roll pitch $pitch (x $x y $y)"; exit 1
  fi
  max_y="$(awk -v a="$max_y" -v b="$y" 'BEGIN { print (b > a ? b : a) }')"
  if grep -q "next: waypoint 2" "$logs/planner_--3d.log"; then reached=1; break; fi
  sleep 0.2
done
echo "last pose: t=$t x=$x y=$y roll=$roll pitch=$pitch; furthest north: $max_y"
grep -m1 -A5 "following" "$logs/arbiter.log" || true
if [ "$reached" != 1 ]; then
  echo "waypoint 1 not reached"
  for log in arbiter controller_--3d terrain_map_--source; do
    echo "--- $log"; tail -12 "$logs/$log.log"
  done
  exit 1
fi
awk -v y="$max_y" 'BEGIN { exit !(y > 2.5) }' || { echo "did not go around the ridge"; exit 1; }

# A busy program can miss a beat (rock_detector's lidar pass takes over a second under the
# sanitizers at x1) and show as stalled for a moment: a topic must be alive within 5 s.
for topic in /terrain /path /decision /goal /rocks; do
  for _ in $(seq 50); do
    list="$("$ihrs" topic list)"
    alive_in "$list" "$topic" && break
    sleep 0.1
  done
  alive_in "$list" "$topic" || { echo "missing: $topic"; grep "^$topic " <<<"$list"; exit 1; }
done
# Rocks: time, count, then 16 rocks of 6 4-byte fields and 4 bytes of padding.
read -r _ rocks _ <<<"$("$ihrs" topic echo "$(seg /rocks)" --as f64,i32,i32x97 --count 1 | tail -1)"
echo "rocks known: $rocks"
if [ "$map" == truth ]; then [ "$rocks" == 6 ] || { echo "expected 6 rocks"; exit 1; }
else [ "$rocks" -ge 1 ] || { echo "no rock found"; tail -5 "$logs/rock_detector_--source.log"; exit 1; }
fi
kill -INT "${pids[@]}"
for p in "${pids[@]}"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
[ ! -x "$bin/viewer3d" ] || [ -s "$logs/view.bmp" ] || { echo "viewer3d saved no picture"; exit 1; }
left="$(mine | grep -c . || true)"
[ "$left" == 0 ] || { echo "segments left behind: $(mine)"; exit 1; }
echo "ok ($map)"
