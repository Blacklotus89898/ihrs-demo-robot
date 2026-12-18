#!/usr/bin/env bash
# Downloads the prebuilt MuJoCo release, checks it and unpacks it in .deps/, where CMake finds it.
# Only sim3d needs it. Usage: scripts/get_mujoco.sh [version]
set -euo pipefail
version="${1:-4.2.0}"
cd "$(dirname "$0")/.."
dest=".deps/mujoco-$version"
[ -d "$dest" ] && exit 0
case "$(uname -m)" in
  x86_64) arch=x86_64 ;;
  aarch64 | arm64) arch=aarch64 ;;
  *) echo "no prebuilt MuJoCo for $(uname -m)" >&2; exit 1 ;;
esac
file="mujoco-$version-linux-$arch.tar.gz"
# Pinned hashes, from the release page when the version was added: a hash downloaded next to the
# file would only prove what HTTPS already does. Add a line to use another version.
case "$version-$arch" in
  4.2.0-x86_64) sha=dcee29be206ff8a6505e976c92276943eefc5b7dc74a5ff3cd2522ef03df3152 ;;
  4.2.0-aarch64) sha=0c4d33b02f9089bfa3b935b5801e53fedd5907aed27a776e8ace91b0f8c18db8 ;;
  *) echo "no pinned hash for MuJoCo $version on $arch" >&2; exit 1 ;;
esac
mkdir -p .deps/dl
curl -fsSL --retry 3 -o ".deps/dl/$file" \
  "https://github.com/google-deepmind/mujoco/releases/download/$version/$file"
echo "$sha  .deps/dl/$file" | sha256sum -c -
tar -xzf ".deps/dl/$file" -C .deps
