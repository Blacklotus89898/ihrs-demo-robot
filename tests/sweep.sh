#!/usr/bin/env bash
# Checks scripts/sweep.sh without running the rover: a stand-in scenario writes fixed rows, and
# the sweep must join them sorted by seed and sum them up. Runs under the system's awk (mawk on
# Ubuntu) and, where gawk is found, under POSIX awk too: no gawk-only functions.
set -euo pipefail
root="$(dirname "$0")/.."
dir="$(mktemp -d)"
trap 'rm -rf "$dir"' EXIT
mkdir "$dir/build"
cat >"$dir/build/scenario" <<'END'
#!/bin/sh
seed=$(echo "$@" | sed 's/.*seed=\([0-9]*\).*/\1/')
csv=$(echo "$@" | sed 's/.*--csv \([^ ]*\).*/\1/')
case $seed in
  1) r=reached t=40.0 ;;
  2) r=timeout t=240.0 ;;
  3) r=done t=60.0 ;; # a mission done counts as reaching the end
  *) r=reached t=50.0 ;;
esac
printf 'seed,map,result,time_s\n%s,truth,%s,%s\n' "$seed" "$r" "$t" >"$csv"
END
chmod +x "$dir/build/scenario"
echo "seed = 0" >"$dir/s.scenario"
mkdir "$dir/posix" # an awk that is POSIX awk, first on PATH
printf '#!/bin/sh\nexec gawk --posix "$@"\n' >"$dir/posix/awk"
chmod +x "$dir/posix/awk"
paths=("$PATH")
command -v gawk >/dev/null && paths+=("$dir/posix:$PATH")
for p in "${paths[@]}"; do
  a="$(PATH="$p" command -v awk)"
  summary="$(PATH="$p" BUILD="$dir/build" "$root/scripts/sweep.sh" "$dir/s.scenario" 1 4 2 \
    "$dir/out.csv" | grep '^reached')"
  [ "$summary" = "reached 3 of 4 (75%), median time 50.0 s" ] ||
    { echo "with $a: '$summary'"; exit 1; }
  [ "$(cut -d, -f1 "$dir/out.csv" | tr '\n' ' ')" = "seed 1 2 3 4 " ] ||
    { echo "with $a: rows not one per seed, sorted:"; cat "$dir/out.csv"; exit 1; }
done
# MIN_REACHED: fewer runs than that reaching the end fails the sweep (for a nightly job).
BUILD="$dir/build" MIN_REACHED=3 "$root/scripts/sweep.sh" "$dir/s.scenario" 1 4 2 "$dir/out.csv" \
  >/dev/null || { echo "3 reached, MIN_REACHED=3: should pass"; exit 1; }
status=0
BUILD="$dir/build" MIN_REACHED=4 "$root/scripts/sweep.sh" "$dir/s.scenario" 1 4 2 "$dir/out.csv" \
  >/dev/null || status=$?
[ "$status" -eq 1 ] || { echo "3 reached, MIN_REACHED=4: exit $status, not 1"; exit 1; }
echo "sweep ok"
