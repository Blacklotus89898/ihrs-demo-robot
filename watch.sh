#!/usr/bin/env bash
# Runs the robot in tmux, with its logs above and all topics below.
# Ctrl+C in the upper pane stops everything.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$PWD/.deps/install/bin:$PATH"

back=":" # what to do at the end, before closing the session
if [ -n "${TMUX:-}" ]; then
  back="$(tmux display-message -p "tmux switch-client -c '#{client_tty}' -t '#{session_id}'")"
fi

tmux new-session -d -s robot -x 120 -y 30 -e "PATH=$PATH" \
  "trap : INT; ./run.sh; $back; tmux kill-session -t robot"
# /odom: time, x, y, heading, speed, turn rate    /cmd_vel: speed, turn rate
# /imu: time, acceleration, turn rate             /goal: x, y, waypoint, laps
tmux split-window -d -t robot \
  "ihrs topic top --as /odom=f64x6 --as /cmd_vel=f64x2 --as /imu=f64x3 --as /goal=f64x2,i32x2"

if [ -n "${TMUX:-}" ]; then
  tmux switch-client -t robot
else
  tmux attach -t robot
fi
