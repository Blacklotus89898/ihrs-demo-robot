#!/usr/bin/env bash
# A whole pickup through the real programs, at 4 times real time, with the rocks from the truth
# or from the lidar. First `collector --auto` must put a rock in the bin within 90 simulated
# seconds: rock 0, beside the first leg, with the truth (the lidar numbers rocks as it finds
# them). Then, with the truth, a plain `collector` and `/collect -1` (the nearest rock) must
# put a second one in within 90 more. Throughout, the rover never tilts 30 degrees; at the end
# all programs exit cleanly and leave no segment behind.
# CI runs it with the truth only: with the lidar about 1 run in 5 fails (grips that miss 3
# times, a rock dropped beside the bin, rocks the lidar loses track of). BOTH=1 tries the second
# pickup with the lidar too.
# Usage: collect.sh <folder with the programs> truth|sensors
# SPEED=1 runs in real time (for slow builds such as sanitizers); LOGS=<folder> keeps the logs.
set -euo pipefail
bin="$1"
rocks="$2"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
logs="${LOGS:-$(mktemp -d)}"
mkdir -p "$logs"
trap 'kill $(jobs -p) 2>/dev/null || true; [ -n "${LOGS:-}" ] || rm -rf "$logs"' EXIT

pids=()
start() { "$bin/$1" "${@:2}" >"$logs/$1${2:+_$2}.log" 2>&1 & pids+=($!); }
start sim3d
sleep 0.5
speed="${SPEED:-4}"
"$ihrs" topic pub /sim_speed "$speed" --as f64 --segment /robot_sim_speed --count 1 >/dev/null
[ "$rocks" == sensors ] && start elevation_mapper
start terrain_map --source "$rocks"
start rock_detector --source "$rocks"
start mux
start controller --3d
start arbiter
for algo in astar prm rrt rrtstar; do start path_planner "$algo" --3d; done
start planner --3d
"$bin/collector" --auto >"$logs/collector_auto.log" 2>&1 &
collector=$!

pose() { "$ihrs" topic echo /pose3d --as f64x7 --count 1 | tail -1; } # t x y z roll pitch yaw
# The ids of the rocks in the bin: time, count, then per rock id, in_bin and 4 floats.
in_bin() {
    "$ihrs" topic echo /rocks_true --as f64,i32,i32x97 --count 1 | tail -1 |
        awk '{ for (k = 0; k < $2; ++k) if ($(4 + 6 * k) == 1) printf "%d ", $(3 + 6 * k) }'
}
fail() {
    echo "$1"
    for log in "$3" planner_--3d controller_--3d; do
        echo "--- $log"; tail -15 "$logs/$log.log"
    done
    exit 1
}
# Waits until the bin holds $1 rocks (rock 0 among them if $2 is 0), for 90 simulated s.
wait_for_bin() {
    local t x y z roll pitch yaw end="" bin_now=""
    for _ in $(seq 1 $((2400 / speed))); do # up to about 120 real s at x4, 480 at x1
        read -r t x y z roll pitch yaw <<<"$(pose)"
        [ -n "$end" ] || end="$(awk -v t="$t" 'BEGIN { print t + 90 }')"
        if awk -v r="$roll" -v p="$pitch" 'BEGIN { exit !(r*r > 0.2742 || p*p > 0.2742) }'; then
            fail "tilted past 30 degrees at t=$t: roll $roll pitch $pitch" "" "$3"
        fi
        bin_now="$(in_bin)"
        if [ "$(wc -w <<<"$bin_now")" -ge "$1" ] &&
            { [ -z "$2" ] || grep -qw "$2" <<<"$bin_now"; }; then
            echo "t=$t in the bin: $bin_now"; return 0
        fi
        awk -v t="$t" -v e="$end" 'BEGIN { exit !(t > e) }' && break
        sleep 0.2
    done
    fail "t=$t: in the bin only [$bin_now], expected $1 rock(s) ${2:+with rock $2}" "" "$3"
}

wait_for_bin 1 "$([ "$rocks" == truth ] && echo 0)" collector_auto
if [ "$rocks" == truth ] || [ -n "${BOTH:-}" ]; then # BOTH=1: the second in sensors too
    # Let it count the rock (rock_detector forgets it then), and stop it before the next pickup
    # gets far: --auto goes on at once, so it is hardly ever seen idle.
    for _ in $(seq 1 100); do
        read -r _ _ _ _ count _ <<<"$("$ihrs" topic echo /collector --as f64,i32x6 --count 1 |
            tail -1)"
        [ "$count" -ge 1 ] && break
        sleep 0.1
    done
    kill -INT "$collector"
    wait "$collector" || { echo "collector --auto: exit $?"; exit 1; }
    # With the lidar, a new collector knows only /rocks: it must no longer list the rock taken
    # (rock_detector can lag behind at x4).
    if [ "$rocks" == sensors ]; then
        for _ in $(seq 1 50); do
            taken="$(grep -o "forgetting rock [0-9]*" "$logs/rock_detector_--source.log" |
                head -1 | cut -d' ' -f3 || true)" # none yet: grep fails
            [ -n "$taken" ] && ! "$ihrs" topic echo /rocks --as f64,i32,i32x97 --count 1 |
                tail -1 | awk -v id="$taken" '{ for (k = 0; k < $2; ++k)
                    if ($(3 + 6 * k) == id) exit 0; exit 1 }' && break
            sleep 0.1
        done
    fi
    "$bin/collector" >"$logs/collector.log" 2>&1 &
    collector=$!
    "$ihrs" topic pub /collect -1 --as f64 --segment /robot_collect --count 1 >/dev/null
    wait_for_bin 2 "" collector
fi

kill -INT "${pids[@]}" "$collector"
for p in "${pids[@]}" "$collector"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
left="$(ls /dev/shm | grep -c '^robot_' || true)"
[ "$left" == 0 ] || { echo "segments left behind: $(ls /dev/shm | grep '^robot_')"; exit 1; }
echo "ok ($rocks)"
