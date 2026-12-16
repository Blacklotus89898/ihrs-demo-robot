#!/usr/bin/env bash
# Builds InHouseROS and installs it in .deps/, so that CMake finds it there.
# Usage: scripts/get_inhouseros.sh [tag or branch]
# The default is main until v0.4.0 is released: the robot needs what comes after v0.3.0.
set -euo pipefail
tag="${1:-main}"
cd "$(dirname "$0")/.."
src=".deps/src-$tag"
[ -d "$src" ] || git -c advice.detachedHead=false clone --quiet --depth 1 --branch "$tag" \
  --recurse-submodules --shallow-submodules https://github.com/Blacklotus89898/InHouseROS.git "$src"
cmake -S "$src" -B "$src/build" -DCMAKE_BUILD_TYPE=Release -DIHRS_BUILD_EXAMPLES=OFF \
  -DIHRS_BUILD_BENCH=OFF -DIHRS_WITH_ZMQ=OFF -DIHRS_BUILD_TESTS=OFF
cmake --build "$src/build" -j"$(nproc)"
cmake --install "$src/build" --prefix .deps/install
