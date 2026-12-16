#!/usr/bin/env bash
# Drives one lap while programs are killed and restarted.
# Usage: drive.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="$(dirname "$0")/../.deps/install/bin/ihrs"
trap 'kill $(jobs -p) 2>/dev/null || true' EXIT

"$bin/planner" 1 & planner=$! # first on purpose: nothing it needs is running
sleep 0.5
"$bin/controller" & controller=$!
sleep 0.5
"$bin/sim" & sim=$!
sleep 2

list="$("$ihrs" topic list)"
echo "$list"
for topic in /odom /imu /cmd_vel /goal; do
  grep -Eq "^$topic .* alive " <<<"$list" || { echo "missing: $topic"; exit 1; }
done

echo "== killing the controller"
kill -9 "$controller"; sleep 1
"$bin/controller" &
sleep 2
echo "== killing the simulator"
kill -9 "$sim"; sleep 1
"$bin/sim" &

for _ in $(seq 60); do
  kill -0 "$planner" 2>/dev/null || { wait "$planner"; echo "lap done"; exit 0; }
  sleep 1
done
echo "no lap within 60 s"
exit 1
