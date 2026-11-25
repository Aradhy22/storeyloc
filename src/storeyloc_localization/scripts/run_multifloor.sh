#!/usr/bin/env bash
# One-shot multi-floor localization of a recording against a StrataSLAM map, then evaluation.
# usage: run_multifloor.sh <recording_dir> <map_dir> <out_dir> [initial_floor=0] [extra launch args...]
# Env: ROS_DOMAIN_ID (default 90); WORLD_FLOOR_PREFIX (default <map_dir>_floor): per-floor survey registration
# files <prefix>{k}_T_world_floor.txt. They are used for (a) the INITIAL pose only (world GT start pose -> initial floor
# frame, like Phase 2's map registration) and (b) evaluation. The localizer itself never sees them.
set -eo pipefail
REC=$(realpath "$1"); MAP=$(realpath "$2"); OUT=$3; INITF=${4:-0}; shift $(( $# < 4 ? $# : 4 ))
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; source "$WS/scripts/env_localhost.sh"; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
mkdir -p "$OUT"; OUT=$(realpath "$OUT")
PREFIX=${WORLD_FLOOR_PREFIX:-${MAP}_floor}
eval "$(python3 "$HERE/prep_start.py" "$REC")"
read X Y Z YAW <<<$(python3 - <<PY
import numpy as np, math
T = np.loadtxt("${PREFIX}${INITF}_T_world_floor.txt").reshape(4, 4); Ti = np.linalg.inv(T)
p = Ti @ np.array([$INIT_X, $INIT_Y, $INIT_Z, 1.0])
print(p[0], p[1], p[2], $INIT_YAW - math.atan2(T[1, 0], T[0, 0]))
PY
)
echo "start sim=$START_SIM offset=$START_OFFSET init floor $INITF pose in floor frame=($X,$Y,$Z,yaw $YAW)"
ZPY=$(ros2 pkg prefix storeyloc_floor_belief)/lib/storeyloc_floor_belief/zones_from_map.py
python3 "$ZPY" "$MAP" "$OUT/zones.yaml" --margin "${ZONE_MARGIN:-1.0}" --heights-out "$OUT/heights.txt"
HEIGHTS="[$(cat "$OUT/heights.txt")]"
ros2 launch storeyloc_localization localize_multifloor.launch.py bag:="$REC/bag" map_dir:="$MAP" \
  zones_file:="$OUT/zones.yaml" floor_heights:="$HEIGHTS" initial_floor:=$INITF x:=$X y:=$Y z:=$Z yaw:=$YAW \
  start_offset:=$START_OFFSET start_sim:=$START_SIM out_dir:="$OUT" "$@" > "$OUT/launch.log" 2>&1 || true
"$WS/.venv-eval/bin/python" "$HERE/eval_multifloor.py" "$OUT" "$REC" "$PREFIX" --map_dir "$MAP"
