#!/usr/bin/env bash
# training/remote/proxmox-lxc.sh against stand-in ssh and pct: every command must reach pct (in
# the container) exactly as written. ssh re-parses its arguments on the host, so an unquoted
# `bash -c 'a && b'` would run b on the Proxmox host itself.
set -euo pipefail
real="$(cd "$(dirname "$0")/.." && pwd)/training/remote/proxmox-lxc.sh"
dir="$(mktemp -d)"
trap 'rm -rf "$dir"' EXIT
# A copy of the script in a tree of its own: stand-in training files, and its own .ct.
tree="$dir/repo"
mkdir -p "$tree/training/remote" "$tree/training/tests" "$tree/training/worlds"
cp "$real" "$tree/training/remote/"
touch "$tree/training/train.py" "$tree/training/requirements.txt" "$tree/training/worlds/1.mjb"
script="$tree/training/remote/proxmox-lxc.sh"

mkdir "$dir/bin"
# ssh: drops its options and the host, then runs the command as a remote shell would.
cat > "$dir/bin/ssh" <<'STUB'
#!/usr/bin/env bash
while [ "$1" = "-o" ]; do shift 2; done
shift
cd "$(dirname "$0")/.." # a leaked command runs in the test's folder, not the repository
exec bash -c "$*"
STUB
# pct: writes its arguments, one per line, and a line "--end--"; reads stdin when it is fed a tar.
cat > "$dir/bin/pct" <<STUB
#!/usr/bin/env bash
printf '%s\n' "\$@" --end-- >> "$dir/pct.log"
case " \$* " in *" tar -xf - "*) cat > /dev/null ;; esac
STUB
# Anything that runs on the "host" outside pct is a leak.
for leak in python3 apt-get; do
  printf '#!/usr/bin/env bash\necho "%s ran on the host" >> "%s/leaks"\n' "$leak" "$dir" \
    > "$dir/bin/$leak"
done
chmod +x "$dir"/bin/*

# Without worlds, setup stops before touching the container.
mv "$tree/training/worlds" "$tree/training/worlds.away"
echo 115 > "$tree/training/remote/.ct"
if PATH="$dir/bin:$PATH" PVE_HOST=test "$script" setup > "$dir/out" 2>&1; then
  echo "setup went on without worlds"; exit 1
fi
grep -q "no worlds" "$dir/out" || { echo "unclear error:"; cat "$dir/out"; exit 1; }
[ ! -s "$dir/pct.log" ] || { echo "setup touched the container before checking"; exit 1; }
mv "$tree/training/worlds.away" "$tree/training/worlds"

PATH="$dir/bin:$PATH" PVE_HOST=test "$script" setup >/dev/null
[ ! -f "$dir/leaks" ] || { cat "$dir/leaks"; exit 1; }
grep -q '^cd /root/demo && python3 -m venv' "$dir/pct.log" ||
  { echo "the venv command did not reach pct as one argument"; cat "$dir/pct.log"; exit 1; }
echo "proxmox lxc ok"
