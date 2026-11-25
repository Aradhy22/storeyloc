#!/usr/bin/env bash
# Replay recorded multi-floor RESULTS in RViz (no lidar, no localizer): floor maps, GT vs estimated path, status, zones.
# usage: show_multifloor.sh <run_dir> <recording_dir> [rate=4] [start_sec]
# Env: ROS_DOMAIN_ID (default 42). Closing RViz stops the replay. Display only.
set -eo pipefail
RUN=$(realpath "$1"); REC=$(realpath "$2"); RATE=${3:-4}
WS=$(cd "$(dirname "$0")/.." && pwd); HERE="$WS/src/storeyloc_localization/scripts"
set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; source "$WS/scripts/env_localhost.sh"; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
START=(); [ -n "${4:-}" ] && START=(--start "$4")
python3 "$HERE/viz_multifloor.py" "$RUN" "$REC" --rate "$RATE" "${START[@]}" --maps_dir "$WS/data/maps" & VIZ=$!
rviz2 -d "$WS/src/storeyloc_localization/rviz/multifloor.rviz" & RVIZ=$!
wait $RVIZ || true
kill -INT $VIZ 2>/dev/null || true
sleep 1; kill -KILL $VIZ 2>/dev/null || true
