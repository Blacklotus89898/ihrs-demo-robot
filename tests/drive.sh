#!/usr/bin/env bash
# Drives one lap while programs are killed and restarted.
# Usage: drive.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
source "$(dirname "$0")/ns.sh"
trap 'kill $(jobs -p) 2>/dev/null || true; rm -f "${log:-}"' EXIT

echo "== Ctrl+C on a program that runs at 1 Hz"
"$bin/planner" & planner=$!
sleep 0.3
[ -e "/dev/shm$(seg /goal)" ] || { echo "planner did not start"; exit 1; }
start=$(date +%s%3N)
kill -INT "$planner"; wait "$planner"
took=$(($(date +%s%3N) - start))
echo "stopped after $took ms"
# Sanitizer builds check for leaks as they exit, which takes longer: CI sets STOP_LIMIT_MS.
[ "$took" -lt "${STOP_LIMIT_MS:-300}" ] || { echo "too slow"; exit 1; }
[ ! -e "/dev/shm$(seg /goal)" ] || { echo "segment left behind"; exit 1; }

"$bin/planner" 1 & planner=$! # first on purpose: nothing it needs is running
sleep 0.5
"$bin/controller" & controller=$!
sleep 0.5
"$bin/mux" & mux=$!
"$bin/mapper" &
for algo in astar prm rrt rrtstar; do "$bin/path_planner" "$algo" & done
log="$(mktemp)"
"$bin/arbiter" >"$log" & arbiter=$!
sleep 0.5
"$bin/sim" & sim=$!
sleep 2

list="$("$ihrs" topic list)"
echo "$list"
for topic in /odom /imu /scan /map /cmd_vel /cmd_vel_auto /goal /clock \
  /path_astar /path_prm /path_rrt /path_rrtstar /path /decision; do
  alive_in "$list" "$topic" || { echo "missing: $topic"; exit 1; }
done

grep -q "following" "$log" || { echo "the arbiter chose no path"; cat "$log"; exit 1; }
grep -m1 -A4 "following" "$log"

echo "== killing the arbiter: the controller drives straight at the goal meanwhile"
kill -9 "$arbiter"; sleep 1
"$bin/arbiter" >/dev/null &
sleep 1
echo "== killing the controller"
kill -9 "$controller"; sleep 1
"$bin/controller" &
sleep 2
echo "== killing the mux"
kill -9 "$mux"; sleep 1
"$bin/mux" &
sleep 2
echo "== killing the simulator"
kill -9 "$sim"; sleep 1
"$bin/sim" &
sleep 0.5

echo "== simulated time: paused, then 4 times as fast"
clock() { "$ihrs" topic echo "$(seg /clock)" --as f64x2 --count 1 | tail -1 | cut -d' ' -f1; }
speed() { "$ihrs" topic pub "$(seg /sim_speed)" "$1" --as f64 --count 1 >/dev/null; }
speed 0; sleep 0.3
a=$(clock); sleep 1; b=$(clock)
echo "paused: $a -> $b"
[ "$a" = "$b" ] || { echo "time went on while paused"; exit 1; }
speed 4; sleep 1; c=$(clock)
echo "x4: $b -> $c in about 1 s"
awk -v b="$b" -v c="$c" 'BEGIN { exit !(c - b > 2.5) }' || { echo "not faster"; exit 1; }

for _ in $(seq 60); do
  kill -0 "$planner" 2>/dev/null || { wait "$planner"; echo "lap done"; exit 0; }
  sleep 1
done
echo "no lap within 60 s"
exit 1
