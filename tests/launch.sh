#!/usr/bin/env bash
# The robot from its launch file: every topic comes up, a killed program and a frozen one are
# restarted, Ctrl+C stops everything and leaves no segment behind. Then the rover's launch
# file (if sim3d was built) comes up and stops cleanly.
# Usage: launch.sh <folder with the programs>
set -euo pipefail
bin="$(cd "$1" && pwd)"
root="$(cd "$(dirname "$0")/.." && pwd)"
ihrs="${IHRS:-$root/.deps/install/bin/ihrs}"
log="$(mktemp)"
trap 'kill $(jobs -p) 2>/dev/null || true; wait; rm -f "$log"' EXIT
export SDL_VIDEODRIVER=dummy SDL_RENDER_DRIVER=software # viewers without a screen

# Waits up to $2 s for the launch's output to hold $1 at least $3 times (default once).
wait_for() {
  for _ in $(seq $(($2 * 10))); do
    [ "$(grep -cF -- "$1" "$log" || true)" -ge "${3:-1}" ] && return 0
    sleep 0.1
  done
  echo "not seen within $2 s: $1"; tail -20 "$log"; exit 1
}
pid_of() { grep -oP "^launch: $1 started \(pid \K[0-9]+" "$log" | tail -1; }
alive() { # every topic named has a live publisher
  local list; list="$("$ihrs" topic list)"
  for topic in "$@"; do grep -Eq "^$topic .* alive " <<<"$list" || return 1; done
}
wait_alive() {
  for _ in $(seq 300); do alive "$@" && return 0; sleep 0.1; done
  echo "not all alive within 30 s: $*"; "$ihrs" topic list; tail -20 "$log"; exit 1
}
stop() { # Ctrl+C: exit 0, nothing left
  kill -INT "$1"
  wait "$1" || { echo "launch exited with $?"; tail -20 "$log"; exit 1; }
  left="$(ls /dev/shm | grep -c '^robot_' || true)"
  [ "$left" == 0 ] || { echo "segments left behind: $(ls /dev/shm | grep '^robot_')"; exit 1; }
}

echo "== the robot"
"$ihrs" launch "$root/launch/robot.launch" build="$bin" >"$log" 2>&1 & launch=$!
wait_alive /odom /cmd_vel /goal /map /decision /path_astar /path_prm /path_rrt /path_rrtstar

kill -KILL "$(pid_of controller)"
wait_for "launch: controller killed by signal 9" 5
wait_for "launch: controller started" 5 2
echo "a killed controller came back"

kill -STOP "$(pid_of mapper)" # alive, but its loop no longer turns
wait_for "launch: mapper stalled: /map silent for" 10
wait_for "launch: mapper started" 10 2
wait_alive /map
echo "a frozen mapper came back"
stop "$launch"

if [ -x "$bin/sim3d" ]; then
  echo "== the rover"
  "$ihrs" launch "$root/launch/rover3d.launch" build="$bin" map=truth >"$log" 2>&1 & launch=$!
  wait_alive /odom /pose3d /terrain /rocks /goal /decision /collector /path_rrtstar
  stop "$launch"
fi
grep -q "restarting" "$log" && { echo "unexpected restart:"; grep "^launch:" "$log"; exit 1; }
echo "launched"
