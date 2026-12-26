#!/usr/bin/env bash
# Drives the 3D rover at 4 times real time, then checks its topics, that it stops without
# commands, that a pause stops time and the lidar, and that the terrain mappers run and exit
# cleanly.
# Usage: drive3d.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
source "$(dirname "$0")/ns.sh"
trap 'kill $(jobs -p) 2>/dev/null || true' EXIT

"$bin/sim3d" & sim=$!
"$bin/elevation_mapper" >/dev/null & emap=$!
"$bin/terrain_map" --source sensors >/dev/null & tmap=$!
sleep 1.5
list="$("$ihrs" topic list)"
echo "$list"
for topic in /odom /imu /clock /pose3d /imu3d /points /elevation_true \
             /elevation /terrain /arm_state /rocks_true; do
  alive_in "$list" "$topic" || { echo "missing: $topic"; exit 1; }
done

speed() {
  "$ihrs" topic pub "$(seg /sim_speed)" "$1" --as f64 --count 1 >/dev/null
}
odom() { "$ihrs" topic echo "$(seg /odom)" --as f64x6 --count 1 | tail -1; } # time x y heading speed turn
clock() { "$ihrs" topic echo "$(seg /clock)" --as f64x2 --count 1 | tail -1 | cut -d' ' -f1; }
scans() { "$ihrs" topic list | awk -v s="$(seg /points)" '$1 == "/points" && $NF == s { print $5 }'; } # samples sent so far
check() { # check <what> <awk condition> <values...>
  local what="$1" cond="$2"; shift 2
  awk -v a="${1:-}" -v b="${2:-}" "BEGIN { exit !($cond) }" || { echo "$what: $*"; exit 1; }
  echo "$what: $*"
}

speed 4
x0="$(odom | cut -d' ' -f2)"
# 1 s at x4 and 0.5 m/s: about 2 m, short of the ridge at x = 3, which would flip it over.
"$ihrs" topic pub "$(seg /cmd_vel)" 0.5 0 --as f64x2 --rate 50 >/dev/null & pub=$!
sleep 1
o="$(odom)"
echo "odom: $o"
grep -Eqi 'nan|inf' <<<"$o" && { echo "odom is not finite"; exit 1; }
check "drove x0 -> x" 'b - a > 1.0' "$x0" "$(cut -d' ' -f2 <<<"$o")"
kill "$pub"; wait "$pub" 2>/dev/null || true
sleep 0.5
check "speed without commands" 'a > -0.05 && a < 0.05' "$(odom | cut -d' ' -f5)"

hz="$("$ihrs" topic hz "$(seg /points)" --for 2 | tail -1)"
echo "points: $hz"
check "lidar turns per real second" 'a > 30 && a < 50' "$(grep -Eo '[0-9.]+' <<<"$hz" | head -1)"

# The arm from the terminal: straight out, fingers open.
"$ihrs" topic pub "$(seg /arm_cmd)" 0 0 0 0 0 0.15 --as f64x6 --rate 20 \
  >/dev/null & arm=$!
sleep 1.5 # 6 simulated s at x4: enough for 2 rad at 0.8 rad/s
kill "$arm"; wait "$arm" 2>/dev/null || true
a="$("$ihrs" topic echo "$(seg /arm_state)" --as f64x12 --count 1 | tail -1)" # time joints[5] opening ...
echo "arm: $a"
check "arm opening" 'a > 0.14' "$(cut -d' ' -f7 <<<"$a")"
check "arm shoulder" 'a > -0.05 && a < 0.05' "$(cut -d' ' -f3 <<<"$a")"
hz="$("$ihrs" topic hz "$(seg /arm_state)" --for 2 | tail -1)"
echo "arm_state: $hz"
check "arm states per real second at x4" 'a > 150 && a < 250' \
  "$(grep -Eo '[0-9.]+' <<<"$hz" | head -1)"

speed 0; sleep 0.3
a="$(clock)"; s="$(scans)"; sleep 0.5
check "paused clock" 'a == b' "$a" "$(clock)"
check "paused lidar" 'a == b' "$s" "$(scans)"
kill -INT "$tmap" "$emap" "$sim"
for p in "$tmap" "$emap" "$sim"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
for seg in points elevation terrain arm_state rocks_true arm_cmd; do
  [ ! -e "/dev/shm$(seg "/$seg")" ] || { echo "segment left behind: $seg"; exit 1; }
done
echo "ok"
