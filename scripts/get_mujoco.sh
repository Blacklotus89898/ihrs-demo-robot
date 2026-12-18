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
url="https://github.com/google-deepmind/mujoco/releases/download/$version"
mkdir -p .deps/dl
(
  cd .deps/dl
  curl -fsSL --retry 3 -o "$file" "$url/$file"
  curl -fsSL --retry 3 -o "$file.sha256" "$url/$file.sha256"
  sha256sum -c "$file.sha256"
)
tar -xzf ".deps/dl/$file" -C .deps
