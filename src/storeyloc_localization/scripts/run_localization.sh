#!/usr/bin/env bash
# One-shot: localize a recording against a map and evaluate.
# usage: run_localization.sh <recording_dir> <map.pcd> <out_dir> [imu=false|true] [registration=NDT_OMP|SMALL_GICP] [rate=1.0] [extra launch args...]
# Env: ROS_DOMAIN_ID (default 90). Needs the workspace built+sourced. Initial pose = GT at start (set to
# whatever you like by calling the launch file directly).
set -eo pipefail
REC=$(realpath "$1"); MAP=$(realpath "$2"); OUT=$3; IMU=${4:-false}; REG=${5:-NDT_OMP}; RATE=${6:-1.0}; shift $(( $# < 6 ? $# : 6 ))
source /opt/ros/jazzy/setup.bash
source "$(dirname "$0")/../../../install/setup.bash" 2>/dev/null || true
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
mkdir -p "$OUT"
HERE=$(cd "$(dirname "$0")" && pwd)
eval "$(python3 "$HERE/prep_start.py" "$REC")"
echo "start sim=$START_SIM offset=$START_OFFSET init=($INIT_X,$INIT_Y,$INIT_Z,yaw $INIT_YAW)"
ros2 launch storeyloc_localization localize_bag.launch.py bag:="$REC/bag" map_pcd:="$MAP" \
  x:=$INIT_X y:=$INIT_Y z:=$INIT_Z yaw:=$INIT_YAW start_offset:=$START_OFFSET rate:=$RATE imu:=$IMU \
  registration:=$REG out_dir:="$OUT" "$@" > "$OUT/launch.log" 2>&1 || true
ZONES=$(find "$(dirname "$HERE")/../storeyloc_sim/worlds" -path "*$(basename "$(dirname "$REC")")*" -name building.json 2>/dev/null | head -1)
EXTRA=""; [ -n "$ZONES" ] && EXTRA="--zones $ZONES"
"$HERE/../../../.venv-eval/bin/python" "$HERE/eval_localization.py" "$OUT" "$REC/groundtruth.tum" \
  --floors "$REC/floors.csv" $EXTRA
