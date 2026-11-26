#!/usr/bin/env bash
# Build the workspace. Extra args are passed to `colcon build`.
# JOBS env var sets make -j (default 6) and colcon parallel workers (default 3, or JOBS if smaller).
# Builds everything in src/ (Phase 4 included: storeyloc_vio, storeyloc_vo, storeyloc_reloc and the patched lidar_localization_ros2;
# run scripts/import_sources.sh first so the localizer patch is applied). --base-paths src: only src/ is searched for packages
# (data/ holds analysis tools and library copies with package.xml files whose names would clash).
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

MAKEFLAGS="-j${make_jobs}" colcon build --base-paths src --symlink-install --parallel-workers "$workers" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON "$@"
