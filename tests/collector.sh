#!/usr/bin/env bash
# The collector's wiring, without driving: /collect 0 asks the planner for a detour 0.5 m short
# of rock 0, which becomes /goal; /collector says it is driving there. /collect 7 (no such
# rock) is refused with a line, and so is a /collect while busy. /carry 0 -3 0 starts the same
# way, and a /carry while busy is refused. All programs exit cleanly and leave no segments behind.
# Usage: collector.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
source "$(dirname "$0")/ns.sh"
logs="$(mktemp -d)"
trap 'kill $(jobs -p) 2>/dev/null || true; rm -rf "$logs"' EXIT

pids=()
start() { "$bin/$1" "${@:2}" >"$logs/$1.log" 2>&1 & pids+=($!); }
start sim3d
sleep 0.5
start rock_detector --source truth
start mux
start planner --3d
start collector
collector_pid=$!
sleep 2

"$ihrs" topic pub "$(seg /collect)" 7 --as f64 --count 1 >/dev/null
sleep 0.5
grep -q "no rock 7" "$logs/collector.log" || { echo "/collect 7 not refused"; exit 1; }

# /goal is published once on a change: listen before asking.
"$ihrs" topic echo "$(seg /goal)" --as f64x2,i32x2 --count 1 >"$logs/goal" 2>&1 & echo_goal=$!
sleep 0.5
"$ihrs" topic pub "$(seg /collect)" 0 --as f64 --count 1 >/dev/null
wait "$echo_goal"
sleep 0.2
# Detour (sent at each update): x y id active.
read -r dx dy _ active <<<"$("$ihrs" topic echo "$(seg /detour)" --as f64x2,i32x2 --count 1 | tail -1)"
echo "detour: ($dx, $dy) active $active"
# Rock 0 lies at (0.8, -1.0); the rover starts at (0, 0): 0.5 m short of it is (0.49, -0.61).
awk -v x="$dx" -v y="$dy" -v a="$active" \
  'BEGIN { exit !(a == 1 && (x - 0.488)^2 + (y + 0.610)^2 < 0.05^2) }' ||
  { echo "wrong detour"; exit 1; }
read -r gx gy waypoint _ <<<"$(tail -1 "$logs/goal")"
echo "goal: ($gx, $gy) waypoint $waypoint"
[ "$waypoint" -ge 1000 ] || { echo "the planner did not take the detour"; exit 1; }
read -r _ state target _ <<<"$("$ihrs" topic echo "$(seg /collector)" --as f64,i32x6 --count 1 | tail -1)"
echo "collector: state $state target $target"
[ "$state" == 1 ] && [ "$target" == 0 ] || { echo "not driving to rock 0"; exit 1; }

"$ihrs" topic pub "$(seg /collect)" 7 --as f64 --count 1 >/dev/null
sleep 0.5
grep -q "busy with rock 0" "$logs/collector.log" || { echo "/collect while busy not refused"; exit 1; }
grep -q "detour to" "$logs/planner.log" || { echo "planner said nothing"; exit 1; }

# The collector stops mid-pickup: the planner drops its detour and goes back to the route.
kill -INT "$collector_pid"
wait "$collector_pid" || { echo "collector exit $?"; exit 1; }
sleep 3
grep -q "back on the route" "$logs/planner.log" || { echo "the detour outlived the collector"; exit 1; }
unset 'pids[-1]'

# /carry (rock, x, y) in a new collector: the same detour to rock 0 first, and while busy,
# another /carry is refused.
start collector
sleep 2
"$ihrs" topic pub "$(seg /carry)" 0 -3 0 --as f64x3 --count 1 >/dev/null
sleep 0.5
read -r _ state target _ <<<"$("$ihrs" topic echo "$(seg /collector)" --as f64,i32x6 --count 1 | tail -1)"
echo "collector after /carry: state $state target $target"
[ "$state" == 1 ] && [ "$target" == 0 ] || { echo "/carry did not start on rock 0"; exit 1; }
read -r dx dy _ active <<<"$("$ihrs" topic echo "$(seg /detour)" --as f64x2,i32x2 --count 1 | tail -1)"
awk -v x="$dx" -v y="$dy" -v a="$active" \
  'BEGIN { exit !(a == 1 && (x - 0.488)^2 + (y + 0.610)^2 < 0.05^2) }' ||
  { echo "wrong detour for /carry: ($dx, $dy)"; exit 1; }
"$ihrs" topic pub "$(seg /carry)" 0 1 1 --as f64x3 --count 1 >/dev/null
sleep 0.5
grep -q "busy with rock 0, /carry ignored" "$logs/collector.log" ||
  { echo "/carry while busy not refused"; exit 1; }

kill -INT "${pids[@]}"
for p in "${pids[@]}"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
left="$(mine | grep -c . || true)"
[ "$left" == 0 ] || { echo "segments left behind: $(mine)"; exit 1; }
cat "$logs/collector.log"
echo "ok"
