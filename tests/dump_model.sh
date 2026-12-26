#!/usr/bin/env bash
# sim3d --dump-model: a seed's model and heights, for training outside the stack.
# Usage: dump_model.sh <folder with the programs>
set -euo pipefail
bin="$1"
dir="$(mktemp -d)"
trap 'rm -rf "$dir"' EXIT

"$bin/sim3d" --seed 3 --dump-model "$dir/a" >/dev/null
[ -s "$dir/a.mjb" ] || { echo "no model"; exit 1; }
[ "$(stat -c %s "$dir/a.heights")" -eq 102400 ] || { echo "heights: not 160 x 160 floats"; exit 1; }
[ "$(stat -c %s "$dir/a.ctrl")" -eq 88 ] || { echo "controls: not 11 doubles"; exit 1; }
[ "$(stat -c %s "$dir/a.cost")" -eq 25600 ] || { echo "costs: not 160 x 160 bytes"; exit 1; }
"$bin/sim3d" --dump-model "$dir/b" --seed 3 >/dev/null
cmp -s "$dir/a.heights" "$dir/b.heights" || { echo "seed 3 twice: different heights"; exit 1; }
"$bin/sim3d" --seed 4 --dump-model "$dir/c" >/dev/null
! cmp -s "$dir/a.heights" "$dir/c.heights" || { echo "seeds 3 and 4: same heights"; exit 1; }

status=0
"$bin/sim3d" --dump-model /nonexistent/dir/w 2>/dev/null || status=$?
[ "$status" -eq 1 ] || { echo "unwritable file: exit $status, not 1"; exit 1; }
status=0
"$bin/sim3d" --dump-model 2>/dev/null || status=$?
[ "$status" -eq 2 ] || { echo "no file name: exit $status, not 2"; exit 1; }
echo "dump model ok"
