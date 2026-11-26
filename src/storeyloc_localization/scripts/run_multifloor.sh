#!/usr/bin/env bash
# One-shot multi-floor localization of a recording against a StrataSLAM map, then evaluation.
# usage: run_multifloor.sh <recording_dir> <map_dir> <out_dir> [initial_floor=0] [extra launch args...]
# Env: COLD=1: cold start (NO initial pose, NO initial floor; initial_floor arg ignored); START_SIM_AT=<sim s>: start the playback
# at this sim time instead of the end of the settle segment; SKIP_EVAL=1: do not run eval_multifloor.py (the trial runner scores).
# Extra args e.g. use_camera_reloc:=true visual_db:=<dir> kidnap_t:= kidnap_x:= ...
# VIO=1 (or the extra arg vio:=true): starts storeyloc_vio (launch arg vio). storeyloc_vio / storeyloc_vo / storeyloc_reloc and the patched
# lidar_localization_ros2 are part of the main build, so NO overlay is sourced by default. Only if VIO_PREFIX=<install dir> is set explicitly
# is that install's setup.bash sourced after the main install (e.g. VIO_PREFIX=$WS/install_vio5 to reproduce a Phase 4 overlay run).
# PHASE3=1: the Phase 3 pipeline exactly (the Phase 3 regression): passes reloc_hypotheses:=false camera_crosscheck:=false
# use_camera_reloc:=false explicitly (the launch defaults are the T7b relocalization: hypothesis tracking on), and switches the three
# T11 safety rules OFF (quality_gate:=false marginal_accept:=false crosscheck_kf_gate:=false; the launch defaults are ON in the Phase 4
# modes). Extra args after these override them.
# Env: ROS_DOMAIN_ID (default 90); WORLD_FLOOR_PREFIX (default <map_dir>_floor): per-floor survey registration
# files <prefix>{k}_T_world_floor.txt. They are used for (a) the INITIAL pose only (world GT start pose -> initial floor
# frame, like Phase 2's map registration) and (b) evaluation. The localizer itself never sees them.
set -eo pipefail
REC=$(realpath "$1"); MAP=$(realpath "$2"); OUT=$3; INITF=${4:-0}; shift $(( $# < 4 ? $# : 4 ))
HERE=$(cd "$(dirname "$0")" && pwd)
WS=$(cd "$HERE/../../.." && pwd)
set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; source "$WS/scripts/env_localhost.sh"; set -u
# vio:=true: storeyloc_vio is part of the main install (scripts/build.sh); VIO=1 adds the argument. An overlay is sourced only if VIO_PREFIX is set.
case " $* " in *" vio:=true "*) VIO=1;; esac
if [ -n "${VIO_PREFIX:-}" ]; then
  set +u; source "$VIO_PREFIX/setup.bash"; set -u
fi
if [ -n "${VIO:-}" ]; then
  VIOARGS=(vio:=true)
else
  VIOARGS=()
fi
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
mkdir -p "$OUT"; OUT=$(realpath "$OUT")
PREFIX=${WORLD_FLOOR_PREFIX:-${MAP}_floor}
eval "$(python3 "$HERE/prep_start.py" "$REC" ${START_SIM_AT:+--sim_time $START_SIM_AT})"
if [ -z "${COLD:-}" ]; then
read X Y Z YAW <<<$(python3 - <<PY
import numpy as np, math
T = np.loadtxt("${PREFIX}${INITF}_T_world_floor.txt").reshape(4, 4); Ti = np.linalg.inv(T)
p = Ti @ np.array([$INIT_X, $INIT_Y, $INIT_Z, 1.0])
print(p[0], p[1], p[2], $INIT_YAW - math.atan2(T[1, 0], T[0, 0]))
PY
)
echo "start sim=$START_SIM offset=$START_OFFSET init floor $INITF pose in floor frame=($X,$Y,$Z,yaw $YAW)"
INITARGS=(initial_floor:=$INITF x:=$X y:=$Y z:=$Z yaw:=$YAW)
else
echo "COLD START: sim=$START_SIM offset=$START_OFFSET (no initial pose, no initial floor)"
INITARGS=()
fi
P3ARGS=()
if [ -n "${PHASE3:-}" ]; then
  P3ARGS=(reloc_hypotheses:=false camera_crosscheck:=false use_camera_reloc:=false quality_gate:=false marginal_accept:=false crosscheck_kf_gate:=false)
  echo "PHASE3=1: ${P3ARGS[*]}"
fi
ZPY=$(ros2 pkg prefix storeyloc_floor_belief)/lib/storeyloc_floor_belief/zones_from_map.py
python3 "$ZPY" "$MAP" "$OUT/zones.yaml" --margin "${ZONE_MARGIN:-1.0}" --heights-out "$OUT/heights.txt"
HEIGHTS="[$(cat "$OUT/heights.txt")]"
ros2 launch storeyloc_localization localize_multifloor.launch.py bag:="$REC/bag" map_dir:="$MAP" \
  zones_file:="$OUT/zones.yaml" floor_heights:="$HEIGHTS" "${INITARGS[@]}" \
  start_offset:=$START_OFFSET start_sim:=$START_SIM out_dir:="$OUT" "${P3ARGS[@]}" "${VIOARGS[@]}" "$@" > "$OUT/launch.log" 2>&1 || true
[ -n "${SKIP_EVAL:-}" ] && exit 0
"$WS/.venv-eval/bin/python" "$HERE/eval_multifloor.py" "$OUT" "$REC" "$PREFIX" --map_dir "$MAP"
