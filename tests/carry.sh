#!/usr/bin/env bash
# Carrying rocks through the real programs, at 4 times real time, with the truth:
# missions/gather.mission carries the two rocks nearest the rover to (-0.5, -2.5) and (0.5, 2)
# and comes back. It must be done within 300 simulated seconds, with a rock within 0.3 m of
# each spot (by /rocks_true), none in the bin, and 2 placed on /collector. At the end all
# programs exit cleanly and leave no segment.
# Usage: carry.sh <folder with the programs>; LOGS=<folder> keeps the logs.
# SPEED=1 runs in real time (for slow builds such as sanitizers).
set -euo pipefail
bin="$1"
here="$(cd "$(dirname "$0")" && pwd)"
ihrs="${IHRS:-$here/../.deps/install/bin/ihrs}"
source "$here/ns.sh"
logs="${LOGS:-$(mktemp -d)}"
mkdir -p "$logs"
trap 'kill $(jobs -p) 2>/dev/null || true; [ -n "${LOGS:-}" ] || rm -rf "$logs"' EXIT

pids=()
start() { "$bin/$1" "${@:2}" >"$logs/$1${2:+_$2}.log" 2>&1 & pids+=($!); }
start sim3d
sleep 0.5
speed="${SPEED:-4}"
"$ihrs" topic pub "$(seg /sim_speed)" "$speed" --as f64 --count 1 >/dev/null
start terrain_map --source truth
start rock_detector --source truth
start mux
start controller --3d
start arbiter
for algo in astar prm rrt rrtstar; do start path_planner "$algo" --3d; done
start collector
"$bin/mission" "$here/../missions/gather.mission" >"$logs/mission.log" 2>&1 &
pids+=($!)

fail() {
    echo "$1"
    for log in mission collector controller_--3d; do
        echo "--- $log"; tail -15 "$logs/$log.log"
    done
    exit 1
}
names=(running paused done failed aborted)
end=""
sleep 1 # mission starts publishing
state=0
for _ in $(seq 1 $((25 * 300 / speed))); do
    read -r t step _ state _ <<<"$("$ihrs" topic echo "$(seg /mission_status)" --as f64,i32x6 \
        --count 1 | tail -1)"
    [ -n "$state" ] || fail "no /mission_status"
    [ -n "$end" ] || end="$(awk -v t="$t" 'BEGIN { print t + 300 }')"
    [ "${names[$state]}" == done ] && break
    [ "${names[$state]}" == failed ] && fail "t=$t: failed at step $step"
    awk -v t="$t" -v e="$end" 'BEGIN { exit !(t > e) }' && fail "t=$t: not done at step $step"
    sleep 0.04
done
[ "${names[$state]}" == done ] || fail "t=$t: still ${names[$state]} at step $step"

# Rocks: time, count, then 16 of id, in bin, x, y, z, size.
layout="f64,i32$(printf ',i32x2,f32x4%.0s' $(seq 16))"
rocks="$("$ihrs" topic echo "$(seg /rocks_true)" --as "$layout" --count 1 | tail -1)"
check="$(awk '{
    near1 = near2 = bin = 0
    for (k = 0; k < $2; ++k) {
        i = 3 + 6 * k
        if ($(i + 1) == 1) ++bin
        if (($(i + 2) + 0.5) ^ 2 + ($(i + 3) + 2.5) ^ 2 < 0.09) ++near1
        if (($(i + 2) - 0.5) ^ 2 + ($(i + 3) - 2) ^ 2 < 0.09) ++near2
    }
    print near1, near2, bin
}' <<<"$rocks")"
read -r near1 near2 in_bin <<<"$check"
read -r _ _ _ _ _ failed placed <<<"$("$ihrs" topic echo "$(seg /collector)" --as f64,i32x6 \
    --count 1 | tail -1)"
echo "done at t=$t: by (-0.5, -2.5) $near1, by (0.5, 2) $near2, in bin $in_bin, placed $placed"
[ "$near1" -ge 1 ] && [ "$near2" -ge 1 ] || fail "a spot has no rock: $rocks"
[ "$in_bin" == 0 ] || fail "$in_bin rock(s) in the bin"
[ "$placed" == 2 ] && [ "$failed" == 0 ] || fail "placed $placed, failed $failed"

kill -INT "${pids[@]}"
for p in "${pids[@]}"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
left="$(mine | grep -c . || true)"
[ "$left" == 0 ] || { echo "segments left behind: $(mine)"; exit 1; }
echo ok
