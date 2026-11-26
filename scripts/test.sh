#!/usr/bin/env bash
# Run colcon tests; exit non-zero if any test fails. Extra args go to `colcon test`. --base-paths src: same package set as scripts/build.sh.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source install/setup.bash
# Loopback-only DDS/Gazebo transport: tests hang in discovery when the Wi-Fi IP changes.
# shellcheck disable=SC1091
source scripts/env_localhost.sh
set -u

rc=0
colcon test --base-paths src "$@" || rc=$?
colcon test-result --all --verbose || rc=$?
exit "$rc"
