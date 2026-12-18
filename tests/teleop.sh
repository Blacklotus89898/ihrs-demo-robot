#!/usr/bin/env bash
# Drives with teleop through a pipe, then gives control back.
# Usage: teleop.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="$(dirname "$0")/../.deps/install/bin/ihrs"
keys="$(mktemp -u)"
mkfifo "$keys"
trap 'kill $(jobs -p) 2>/dev/null || true; rm -f "$keys"' EXIT

"$bin/sim" & "$bin/mux" &
"$bin/teleop" <"$keys" >/dev/null &
exec 3>"$keys" # keep the pipe open

speed() { # the robot's speed, from /odom: time x y heading speed turn
  "$ihrs" topic echo /odom --as f64x6 --count 1 | awk '{print $5}'
}
expect() { # expect <what> <awk condition on $1>
  local s; s="$(speed)"
  awk -v v="$s" "BEGIN { exit !($2) }" || { echo "$1: speed $s"; exit 1; }
  echo "$1: speed $s"
}

sleep 1
printf 'twwwww' >&3 # take control, 0.5 m/s
sleep 1.5
expect "driving" 'v > 0.45 && v < 0.55'
printf ' ' >&3
sleep 1
expect "stopped by space" 'v > -0.02 && v < 0.02'
printf 'ww' >&3
sleep 1
printf 't' >&3 # give control back; no controller runs, so the robot stops
sleep 1.5
expect "released" 'v > -0.02 && v < 0.02'
printf 'q' >&3
wait %3 2>/dev/null || true
echo "teleop ok"
