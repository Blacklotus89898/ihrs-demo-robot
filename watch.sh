#!/usr/bin/env bash
# Runs the robot in tmux: logs at the top, the arbiter's decisions, all topics, and the
# keyboard at the bottom.
# Ctrl+C in the upper pane stops everything.
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$PWD/.deps/install/bin:$PATH"

back=":" # what to do at the end, before closing the session
if [ -n "${TMUX:-}" ]; then
  back="$(tmux display-message -p "tmux switch-client -c '#{client_tty}' -t '#{session_id}'")"
fi

log="$(mktemp)" # the launch's output, for the arbiter's pane
tmux new-session -d -s robot -x 120 -y 30 -e "PATH=$PATH" \
  "trap : INT; ./run.sh 2>&1 | tee -i '$log'; rm -f '$log'; $back; tmux kill-session -t robot"
# Which planner the robot follows, and every planner's score: the arbiter's lines.
tmux split-window -d -h -t robot \
  "tail -n +1 -F '$log' 2>/dev/null | grep --line-buffered '^\[arbiter\] ' | cut -c11-"
# /odom: time, x, y, heading, speed, turn rate    /cmd_vel: speed, turn rate
# /imu: time, acceleration, turn rate             /goal: x, y, waypoint, laps
tmux split-window -d -t robot \
  "ihrs topic top --as /odom=f64x6 --as /cmd_vel=f64x2 --as /cmd_vel_auto=f64x2 --as /teleop=f64x2 --as /imu=f64x3 --as /goal=f64x2,i32x2 --as /decision=f64,i32x6,f32x20 --as /clock=f64x2 --as /sim_speed=f64"
# The keyboard: press t in this pane to drive, t again to give control back.
tmux split-window -t robot -l 4 "build/teleop"

if [ -n "${TMUX:-}" ]; then
  tmux switch-client -t robot
else
  tmux attach -t robot
fi
