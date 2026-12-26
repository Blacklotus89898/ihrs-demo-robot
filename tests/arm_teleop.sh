#!/usr/bin/env bash
# Moves the 3D rover's arm from teleop, through the mux: arm mode, take control, jog the waist.
# Usage: arm_teleop.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
source "$(dirname "$0")/ns.sh"
keys="$(mktemp -u)"
mkfifo "$keys"
trap 'kill $(jobs -p) 2>/dev/null || true; rm -f "$keys"' EXIT

"$bin/sim3d" & sim=$!
"$bin/mux" >/dev/null & mux=$!
"$bin/teleop" <"$keys" >/dev/null & teleop=$!
exec 3>"$keys" # keep the pipe open

joint() { # joint <k>: from /arm_state, time joints[5] opening pads[2] tip[3]
  "$ihrs" topic echo "$(seg /arm_state)" --as f64x12 --count 1 | tail -1 | cut -d' ' -f$(($1 + 2))
}
check() { # check <what> <awk condition> <values...>
  local what="$1" cond="$2"; shift 2
  awk -v a="${1:-}" -v b="${2:-}" "BEGIN { exit !($cond) }" || { echo "$what: $*"; exit 1; }
  echo "$what: $*"
}

sleep 1.5
w0="$(joint 0)"
printf 'mt' >&3   # arm mode, take control
sleep 0.5
printf 'wwww' >&3 # waist +0.2 rad
sleep 1.5
check "waist jogged by 0.2" 'b - a > 0.17 && b - a < 0.23' "$w0" "$(joint 0)"
speed="$("$ihrs" topic echo "$(seg /cmd_vel)" --as f64x2 --count 1 | tail -1 | cut -d' ' -f1)"
check "rover held still" 'a == 0' "$speed"
s0="$(joint 1)"
printf 'dww' >&3  # the shoulder, +0.1 rad
sleep 1.5
check "shoulder jogged by 0.1" 'b - a > 0.08 && b - a < 0.12' "$s0" "$(joint 1)"
printf 'tq' >&3
wait "$teleop" || { echo "teleop exit $?"; exit 1; }
kill -INT "$mux" "$sim"
for p in "$mux" "$sim"; do wait "$p" || { echo "exit $? from pid $p"; exit 1; }; done
for seg in arm_teleop arm_cmd arm_state; do
  [ ! -e "/dev/shm$(seg "/$seg")" ] || { echo "segment left behind: $seg"; exit 1; }
done
echo "arm teleop ok"
