#!/usr/bin/env bash
# Run colcon tests; exit non-zero if any test fails. Extra args go to `colcon test`.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source install/setup.bash
set -u

rc=0
colcon test "$@" || rc=$?
colcon test-result --all --verbose || rc=$?
exit "$rc"
