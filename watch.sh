#!/usr/bin/env bash
# Runs the robot in tmux, with its logs and every topic side by side.
# Ctrl+C in the first pane stops everything.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$PWD/.deps/install/bin:$PATH"
pane() { tmux split-window -d -t robot "$1"; tmux select-layout -t robot tiled; }

tmux new-session -d -s robot -x 200 -y 50 -e "PATH=$PATH" \
  "trap : INT; ./run.sh; tmux kill-session -t robot"
sleep 1 # `ihrs topic echo` needs the topic to exist
pane "watch -t -n 1 ihrs topic list"
pane "ihrs topic echo /odom --as f64x6"      # time, x, y, heading, speed, turn rate
pane "ihrs topic echo /cmd_vel --as f64x2"   # speed, turn rate
pane "ihrs topic echo /imu --as f64x3"       # time, acceleration, turn rate
pane "ihrs topic echo /goal --as f64x2,i32x2" # x, y, waypoint, laps
if [ -n "${TMUX:-}" ]; then
  tmux set -t robot detach-on-destroy off # go back to the old session at the end
  tmux switch-client -t robot
else
  tmux attach -t robot
fi
