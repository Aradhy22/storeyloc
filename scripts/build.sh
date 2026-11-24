#!/usr/bin/env bash
# Build the workspace. Extra args are passed to `colcon build`.
# JOBS env var sets make -j (default 6) and colcon parallel workers (default 3, or JOBS if smaller).
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u

if [ -n "${JOBS:-}" ]; then
  make_jobs="$JOBS"
  workers="$JOBS"
else
  make_jobs=6
  workers=3
fi

MAKEFLAGS="-j${make_jobs}" colcon build --symlink-install --parallel-workers "$workers" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "$@"
