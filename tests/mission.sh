#!/usr/bin/env bash
# Missions through the real programs, at 4 times real time, with the truth. A bad mission file
# stops `mission` with exit 2 and the file's line. Then missions/tour.mission (two drives, a
# pickup, a wait, back to the start) must be done within 240 simulated seconds, with a rock in
# the bin. Then a second mission, aborted with /mission_cmd 3 during its first drive, must say
# aborted and hold the rover still. At the end all programs exit cleanly and leave no segment.
# Usage: mission.sh <folder with the programs>; LOGS=<folder> keeps the logs.
# SPEED=1 runs in real time (for slow builds such as sanitizers).
set -euo pipefail
bin="$1"
here="$(cd "$(dirname "$0")" && pwd)"
ihrs="${IHRS:-$here/../.deps/install/bin/ihrs}"
source "$here/ns.sh"
logs="${LOGS:-$(mktemp -d)}"
mkdir -p "$logs"
trap 'kill $(jobs -p) 2>/dev/null || true; [ -n "${LOGS:-}" ] || rm -rf "$logs"' EXIT

printf 'drive_to 1 1\nfly 2 3\n' >"$logs/bad.mission"
set +e
"$bin/mission" "$logs/bad.mission" >"$logs/bad.log" 2>&1
code=$?
set -e
[ "$code" == 2 ] || { echo "bad mission: exit $code, expected 2"; exit 1; }
grep -q "bad.mission:2: unknown step 'fly'" "$logs/bad.log" ||
    { echo "bad mission: said $(cat "$logs/bad.log")"; exit 1; }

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
"$bin/mission" "$here/../missions/tour.mission" >"$logs/mission.log" 2>&1 &
mission=$!

status() { "$ihrs" topic echo "$(seg /mission_status)" --as f64,i32x6 --count 1 | tail -1; }
names=(running paused done failed aborted)
fail() {
    echo "$1"
    for log in mission collector controller_--3d; do
        echo "--- $log"; tail -15 "$logs/$log.log"
    done
    exit 1
}
# Waits for mission state $1 (a name) for $2 simulated s; leaves t and step set.
wait_for() {
    local end="" state=""
    for _ in $(seq 1 $((25 * $2 / speed))); do # 25 checks per real s at most
        read -r t step _ state _ <<<"$(status)"
        [ -n "$end" ] || end="$(awk -v t="$t" -v d="$2" 'BEGIN { print t + d }')"
        [ "${names[$state]}" == "$1" ] && return 0
        [ "${names[$state]}" == failed ] && fail "t=$t: failed at step $step"
        awk -v t="$t" -v e="$end" 'BEGIN { exit !(t > e) }' && break
        sleep 0.04
    done
    fail "t=$t: still ${names[$state]} at step $step, expected $1"
}

wait_for done 240
in_bin="$("$ihrs" topic echo "$(seg /rocks_true)" --as f64,i32,i32x97 --count 1 | tail -1 |
    awk '{ n = 0; for (k = 0; k < $2; ++k) if ($(4 + 6 * k) == 1) ++n; print n }')"
[ "$in_bin" -ge 1 ] || fail "done at t=$t with no rock in the bin"
grep -q "step 2/5: pick nearest" "$logs/mission.log" || fail "the pick was not printed"
echo "tour done at t=$t, $in_bin rock(s) in the bin"

kill -INT "$mission"
wait "$mission" || fail "mission: exit $?"
printf 'drive_to 6 5\nreturn\n' >"$logs/far.mission"
"$bin/mission" "$logs/far.mission" >"$logs/mission.log" 2>&1 &
mission=$!
wait_for running 10
sleep 1
"$ihrs" topic pub "$(seg /mission_cmd)" 3 --as f64 --count 1 >/dev/null
wait_for aborted 10
[ "$step" == 1 ] || fail "aborted at step $step, expected 1"
sleep 2 # held: the rover stops near where it was aborted
read -r _ x1 y1 _ <<<"$("$ihrs" topic echo "$(seg /odom)" --as f64x6 --count 1 | tail -1)"
sleep 2
read -r _ x2 y2 _ <<<"$("$ihrs" topic echo "$(seg /odom)" --as f64x6 --count 1 | tail -1)"
[ -n "$x1" ] && [ -n "$x2" ] || fail "no /odom"
awk -v a="$x1" -v b="$y1" -v c="$x2" -v d="$y2" \
    'BEGIN { exit !((a - c) ^ 2 + (b - d) ^ 2 < 0.01) }' ||
    fail "moved after abort: ($x1, $y1) to ($x2, $y2)"
echo "aborted and held at ($x2, $y2)"

kill -INT "${pids[@]}" "$mission"
for p in "${pids[@]}" "$mission"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
left="$(mine | grep -c . || true)"
[ "$left" == 0 ] || { echo "segments left behind: $(mine)"; exit 1; }
echo ok
