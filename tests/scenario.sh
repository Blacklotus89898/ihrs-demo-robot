#!/usr/bin/env bash
# Runs two scenarios with the scenario program. Seed 0 on the true heights must drive its lap
# and give one CSV row that says so. Seed 1 (a drawn world), with a short time limit, must give
# a row too, whatever its result. No segment may be left behind.
# Usage: scenario.sh <folder with the programs>
# SPEED=1 runs in real time (for slow builds such as sanitizers).
set -euo pipefail
bin="$1"
source "$(dirname "$0")/ns.sh" # the scenario program picks its own namespaces: this is unused
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
speed="${SPEED:-8}"
cat >"$tmp/lap.scenario" <<END
# one lap of the demo's world, planned on the real heights
seed = 0
map = truth
speed = $speed
time_limit = 240
END
before="$(ls /dev/shm | grep -c '^robot_s[0-9]*_' || true)"

status=0
"$bin/scenario" "$tmp/lap.scenario" --csv "$tmp/r.csv" || status=$?
cat "$tmp/r.csv"
[ "$status" -eq 0 ] || { echo "seed 0 did not reach the end: exit $status"; exit 1; }
[ "$(wc -l <"$tmp/r.csv")" -eq 2 ] || { echo "expected a header and one row"; exit 1; }
head -1 "$tmp/r.csv" | grep -q '^seed,map,result,' || { echo "no header"; exit 1; }
row="$(tail -1 "$tmp/r.csv")"
[ "$(awk -F, '{print NF}' <<<"$row")" -eq 14 ] || { echo "the row has not 14 fields"; exit 1; }
grep -q '^0,truth,reached,' <<<"$row" || { echo "not reached: $row"; exit 1; }

status=0
"$bin/scenario" "$tmp/lap.scenario" seed=1 map=sensors time_limit=20 --csv "$tmp/r.csv" ||
  status=$?
[ "$status" -le 1 ] || { echo "seed 1: exit $status"; exit 1; }
[ "$(wc -l <"$tmp/r.csv")" -eq 3 ] || { echo "seed 1 gave no row"; cat "$tmp/r.csv"; exit 1; }
tail -1 "$tmp/r.csv" | grep -Eq '^1,sensors,(reached|tipped|timeout|failed),' ||
  { echo "bad row: $(tail -1 "$tmp/r.csv")"; exit 1; }

after="$(ls /dev/shm | grep -c '^robot_s[0-9]*_' || true)"
[ "$after" -le "$before" ] || { echo "segments left:"; ls /dev/shm | grep '^robot_s'; exit 1; }
echo "scenario ok"
