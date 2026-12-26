#!/usr/bin/env bash
# Records the robot for 3 s, stops it, and plays the recording back: the topics come back.
# Usage: replay.sh <folder with the programs>
set -euo pipefail
bin="$1"
ihrs="${IHRS:-$(dirname "$0")/../.deps/install/bin/ihrs}"
source "$(dirname "$0")/ns.sh"
bag="$(mktemp -u).bag"
trap 'kill $(jobs -p) 2>/dev/null || true; wait; rm -f "$bag"' EXIT

robot=()
for program in sim mux controller planner mapper arbiter; do "$bin/$program" >/dev/null & robot+=($!); done
sleep 1
segments=(); for topic in /odom /scan /map /clock /decision; do segments+=("$(seg $topic)"); done
"$ihrs" bag record "$bag" "${segments[@]}" --for 3 2>&1 | tail -6
kill -INT "${robot[@]}"; wait "${robot[@]}" 2>/dev/null || true

info="$("$ihrs" bag info "$bag")"
echo "$info"
for topic in /odom /scan /map /clock /decision; do
  grep -Eq "^$topic +[A-Za-z]+ +[0-9]+ +[1-9]" <<<"$info" || { echo "not recorded: $topic"; exit 1; }
done

# At the recorded speed, the 3 s play outlasts the checks below even on a slow machine.
"$ihrs" bag play "$bag" & play=$!
sleep 0.5
list="$("$ihrs" topic list)"
for topic in /odom /scan /clock; do
  alive_in "$list" "$topic" || { echo "not played: $topic"; exit 1; }
done
"$ihrs" topic hz "$(seg /odom)" --for 1 | tail -1
wait "$play"
echo "replayed"
