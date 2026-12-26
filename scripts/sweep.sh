#!/usr/bin/env bash
# Runs one scenario over many seeds, side by side, and sums them up: one CSV with a row per
# seed (sorted), and a line with how many reached the end of their lap (or, for a mission, did it:
# result done counts as reached).
# Usage: scripts/sweep.sh <scenario file> <first seed> <count> [jobs] [results.csv]
#   jobs         runs at a time (default: cores / 4, at least 1: each run is a dozen programs)
#   results.csv  default sweep.csv
# BUILD=<folder> takes the programs from there (default build).
# MIN_REACHED=N fails the sweep (exit 1) when fewer than N runs reach the end of their lap.
set -euo pipefail
[ $# -ge 3 ] || { sed -n 4,8p "$0" | sed 's/^# //'; exit 2; }
file="$1"
first="$2"
count="$3"
jobs="${4:-$(( $(nproc) / 4 > 0 ? $(nproc) / 4 : 1 ))}"
out="${5:-sweep.csv}"
[[ "$first" =~ ^[0-9]+$ && "$count" =~ ^[1-9][0-9]*$ && "$jobs" =~ ^[1-9][0-9]*$ ]] ||
  { echo "first seed, count and jobs must be numbers"; exit 2; }
[ -r "$file" ] || { echo "cannot read $file"; exit 2; }
scenario="${BUILD:-$(dirname "$0")/../build}/scenario"
[ -x "$scenario" ] ||
  { echo "$scenario was not built (MuJoCo missing: scripts/get_mujoco.sh)"; exit 1; }
rows="$(mktemp -d)"
trap 'rm -rf "$rows"' EXIT

echo "$count runs from seed $first, $jobs at a time"
seq "$first" $((first + count - 1)) |
  xargs -P "$jobs" -I{} sh -c '"$1" "$2" seed={} --csv "$3/{}.csv" >"$3/{}.log" 2>&1 || true' \
    _ "$scenario" "$file" "$rows"
{
  head -1 "$(ls "$rows"/*.csv | head -1)"
  tail -q -n 1 "$rows"/*.csv | sort -t, -k1,1n
} >"$out"
missing=$((count - $(tail -n +2 "$out" | wc -l)))
[ "$missing" -eq 0 ] || echo "$missing run(s) gave no row: see a log with scenario alone"
# The median time of the runs that reached the end; plain awk (no asort, which only gawk has).
median="$(tail -n +2 "$out" | awk -F, '$3 == "reached" || $3 == "done" { print $4 }' | sort -n |
  awk '{ t[NR] = $1 } END { if (NR == 0) print "-"; else if (NR % 2) print t[(NR + 1) / 2]
                   else print (t[NR / 2] + t[NR / 2 + 1]) / 2 }')"
tail -n +2 "$out" | awk -F, -v median="$median" '{ n++; if ($3 == "reached" || $3 == "done") r++ }
  END { printf "reached %d of %d (%d%%), median time %s s\n", r, n, n ? 100 * r / n : 0, median }'
echo "rows in $out"
if [ -n "${MIN_REACHED:-}" ]; then
  [[ "$MIN_REACHED" =~ ^[0-9]+$ ]] || { echo "MIN_REACHED must be a number"; exit 2; }
  reached="$(tail -n +2 "$out" | awk -F, '$3 == "reached" || $3 == "done"' | wc -l)"
  [ "$reached" -ge "$MIN_REACHED" ] ||
    { echo "only $reached reached the end, $MIN_REACHED needed"; exit 1; }
fi
