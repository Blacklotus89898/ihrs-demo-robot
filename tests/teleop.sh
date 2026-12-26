#!/usr/bin/env bash
# Drives with teleop through a pipe, then gives control back.
# Usage: teleop.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="$(dirname "$0")/../.deps/install/bin/ihrs"
source "$(dirname "$0")/ns.sh"
keys="$(mktemp -u)"
mkfifo "$keys"
trap 'kill $(jobs -p) 2>/dev/null || true; rm -f "$keys"' EXIT

"$bin/sim" & "$bin/mux" &
"$bin/teleop" <"$keys" >/dev/null &
exec 3>"$keys" # keep the pipe open

speed() { # the robot's speed, from /odom: time x y heading speed turn
  "$ihrs" topic echo "$(seg /odom)" --as f64x6 --count 1 | awk '{print $5}'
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
sleep 0.5

# Without teleop, `ihrs topic pub` drives the robot the same way.
"$ihrs" topic pub "$(seg /teleop)" 0.3 0 --as f64x2 --rate 20 &
sleep 1.5
expect "ihrs topic pub" 'v > 0.27 && v < 0.33'
echo "teleop ok"
