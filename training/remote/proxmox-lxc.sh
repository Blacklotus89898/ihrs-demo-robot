#!/usr/bin/env bash
# Trains the driver in a throwaway LXC container on a Proxmox host, then removes it. Everything
# goes through `ssh $PVE_HOST` and `pct exec`: the container needs no SSH server and no keys.
#
# Usage: PVE_HOST=root@<host> training/remote/proxmox-lxc.sh <step> [args]
#   plan                 shows what create would do (template, id, sizes), changes nothing
#   create               creates and starts the container, prints its id (saved in .ct)
#   setup                installs Python, copies training/ and the exported worlds, runs pytest
#   train [min] [name]   starts train.py in the background (default 60 min, name from the clock)
#   status [name]        the run's last lines
#   fetch [name]         copies training/runs/<name>/ back here
#   destroy              stops and deletes the container, after you type its id
#
# Settings (environment): CORES (16), MEMORY_MB (6144, a hard cap), DISK_GB (10),
# STORAGE (local-lvm), BRIDGE (vmbr0), CT_NAME (ihrs-train). Worlds come from training/worlds/:
# run a short train.py here first, or let it export them.
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../.." && pwd)"
state="$here/.ct"
: "${PVE_HOST:?set PVE_HOST to the Proxmox host to ssh to, for example root@pve}"
CORES="${CORES:-16}"
MEMORY_MB="${MEMORY_MB:-6144}"
DISK_GB="${DISK_GB:-10}"
STORAGE="${STORAGE:-local-lvm}"
BRIDGE="${BRIDGE:-vmbr0}"
CT_NAME="${CT_NAME:-ihrs-train}"
for v in CORES MEMORY_MB DISK_GB; do
  [[ "${!v}" =~ ^[0-9]+$ ]] || { echo "$v must be a number"; exit 2; }
done

# ssh hands the host's shell one string, which it splits again: quote every argument, or
# `in_ct bash -c 'a && b'` would run b on the host. host_sh sends a shell line as it is.
host_sh() { ssh -o BatchMode=yes -o ConnectTimeout=10 "$PVE_HOST" "$1"; }
host() { host_sh "$(printf '%q ' "$@")"; }
ct_id() {
  [ -f "$state" ] || { echo "no container yet: run create first"; exit 1; }
  cat "$state"
}
in_ct() { local id; id="$(ct_id)"; host pct exec "$id" -- "$@"; }

# The newest Debian standard template already on the host, 13 before 12.
template() {
  host_sh "pveam list local 2>/dev/null | awk '{print \$1}' | grep -E 'debian-1[23]-standard' |
        sort -V | tail -1"
}

step="${1:-}"
shift || true
case "$step" in
  plan)
    echo "host: $(host hostname) ($(host pveversion | cut -d/ -f1-2))"
    echo "template: $(template || true)"
    echo "next id: $(host pvesh get /cluster/nextid)"
    echo "would create: $CORES cores, ${MEMORY_MB} MB (no swap), ${DISK_GB} GB on $STORAGE," \
         "DHCP on $BRIDGE, unprivileged, not started at boot, tagged throwaway"
    ;;
  create)
    [ ! -f "$state" ] || { echo "a container exists already: $(cat "$state")"; exit 1; }
    tpl="$(template)"
    [ -n "$tpl" ] || { echo "no Debian 12/13 template on the host: pveam download one"; exit 1; }
    id="$(host pvesh get /cluster/nextid)"
    host pct create "$id" "$tpl" --hostname "$CT_NAME" --cores "$CORES" --memory "$MEMORY_MB" \
      --swap 0 --rootfs "$STORAGE:$DISK_GB" --net0 "name=eth0,bridge=$BRIDGE,ip=dhcp" \
      --unprivileged 1 --features nesting=1 --onboot 0 --tags throwaway \
      --description "InHouseROS demo: driver training. Throwaway: proxmox-lxc.sh destroy."
    echo "$id" > "$state"
    host pct start "$id"
    for _ in $(seq 30); do # DHCP and DNS
      host pct exec "$id" -- getent hosts deb.debian.org >/dev/null 2>&1 && break
      sleep 2
    done
    echo "container $id is up"
    ;;
  setup)
    compgen -G "$root/training/worlds/*.mjb" > /dev/null ||
      { echo "no worlds in training/worlds/: run a short train.py here first"; exit 1; }
    in_ct bash -c 'export DEBIAN_FRONTEND=noninteractive; apt-get update -qq &&
                   apt-get install -y -qq python3-venv ca-certificates >/dev/null'
    in_ct mkdir -p /root/demo
    (cd "$root" &&
      tar -cf - training/*.py training/requirements.txt training/tests training/worlds) |
      in_ct tar -xf - -C /root/demo
    in_ct bash -c 'cd /root/demo && python3 -m venv training/.venv &&
                   training/.venv/bin/pip install -q -r training/requirements.txt \
                     --extra-index-url https://download.pytorch.org/whl/cpu &&
                   training/.venv/bin/pytest -q training/tests 2>&1 | tail -1'
    ;;
  train)
    minutes="${1:-60}"
    name="${2:-$(date +%Y%m%d-%H%M%S)}"
    [[ "$minutes" =~ ^[0-9]+$ && "$name" =~ ^[A-Za-z0-9._-]+$ ]] ||
      { echo "bad minutes or name"; exit 2; }
    in_ct bash -c "cd /root/demo && mkdir -p training/runs && setsid -f \
      training/.venv/bin/python training/train.py --minutes $minutes --envs $CORES --name $name \
      > training/runs/$name.log 2>&1 < /dev/null"
    echo "training $name for $minutes min; see: $0 status $name"
    ;;
  status)
    name="${1:?name of the run}"
    in_ct tail -n 5 "/root/demo/training/runs/$name.log"
    ;;
  fetch)
    name="${1:?name of the run}"
    mkdir -p "$root/training/runs"
    in_ct tar -C /root/demo/training/runs -cf - "$name" "$name.log" |
      tar -xf - -C "$root/training/runs"
    echo "in training/runs/$name/"
    ;;
  destroy)
    id="$(ct_id)"
    echo "This deletes container $id on $(host hostname) and everything in it."
    read -r -p "Type its id to go on: " typed
    [ "$typed" = "$id" ] || { echo "not deleted"; exit 1; }
    host pct stop "$id" || true
    host pct destroy "$id" --purge
    rm -f "$state"
    echo "container $id deleted"
    ;;
  *)
    sed -n 2,16p "$0"
    exit 2
    ;;
esac
