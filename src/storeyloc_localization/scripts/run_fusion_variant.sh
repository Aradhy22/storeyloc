#!/usr/bin/env bash
# One localization run of the Phase 4 T6b matrix (LiDAR-only vs VIO-seeded, with / without solution remapping).
# usage: run_fusion_variant.sh <recording_dir> <map.pcd> <out_dir> <NDT_OMP|SMALL_GICP> <imu|vio> <remap 0|1> <scan_max_range_m>
# imu: IMU preintegration seed (LiDAR-only).  vio: VIO odom->base_link TF seed (storeyloc_vio), IMU preintegration off.
# remap 1 needs SMALL_GICP (patches/lidar_localization_ros2/0001-*). Initial pose = ground truth at the playback start
# (prep_start.py); the localizer never sees ground truth. Never run this on held-out recordings (c02, t02, s10).
# Held-out recordings (c02, t02, s10) are refused unless HELDOUT_RUN=1 and FREEZE_MANIFEST=<sha256 manifest> that verifies.
# Env: OVERLAYS     install dirs (relative to the workspace) sourced in order, default "install" (the main install holds storeyloc_vio and the
#                   patched lidar_localization_ros2, no overlay needed); e.g. OVERLAYS="install install_ll6" to compare against a Phase 4 overlay
#      ROS_DOMAIN_ID default 90   START_MARGIN s after the end of the settle segment (default 0.1: the VIO needs a still window)
#      DEG_THR translation eigenvalue threshold (default: the node's default)   PARAMS extra localizer parameters (yaml flow map)
#      ZONES building.json for the zone score   EVAL_PY python with evo (default <ws>/.venv-eval/bin/python)
set -eo pipefail
REC=$(realpath "$1"); MAP=$(realpath "$2"); OUT=$3; REG=$4; SEED=$5; REMAP=$6; RANGE=$7
HERE=$(cd "$(dirname "$0")" && pwd); WS=$(cd "$HERE/../../.." && pwd)
# Held-out guard: these recordings may only be run in a frozen evaluation (HELDOUT_RUN=1 and a freeze manifest whose
# sha256 entries all verify; entry paths are relative to the workspace root).
case "$REC" in
  */long_corridor/c02|*/long_corridor/c02/*|*/long_tunnel/t02|*/long_tunnel/t02/*|*/three_floor_identical/s10|*/three_floor_identical/s10/*)
    if [ "${HELDOUT_RUN:-}" != 1 ] || [ -z "${FREEZE_MANIFEST:-}" ] || [ ! -f "$FREEZE_MANIFEST" ]; then
      echo "REFUSED: $REC is a held-out recording. Needs HELDOUT_RUN=1 and FREEZE_MANIFEST=<existing sha256 manifest>." >&2; exit 4
    fi
    if ! (cd "$WS" && sha256sum --quiet -c "$(realpath "$FREEZE_MANIFEST")"); then
      echo "REFUSED: freeze manifest $FREEZE_MANIFEST does not verify (sha256sum -c failed)." >&2; exit 4
    fi
    echo "held-out run: freeze manifest $FREEZE_MANIFEST verified" ;;
esac
set +u; source /opt/ros/jazzy/setup.bash
for o in ${OVERLAYS:-install}; do source "$WS/$o/setup.bash"; done
source "$WS/scripts/env_localhost.sh"; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
mkdir -p "$OUT"; OUT=$(realpath "$OUT")
CFG=$OUT/params.yaml
python3 - "$HERE/../config/lidar_localization_sim.yaml" "$CFG" "$RANGE" "$REG" "$REMAP" "${DEG_THR:-}" "${PARAMS:-}" <<'PY'
import sys, yaml
c = yaml.safe_load(open(sys.argv[1])); p = c['/**']['ros__parameters']
p['scan_max_range'] = float(sys.argv[3])
if sys.argv[4] == 'SMALL_GICP':
    p['enable_gicp_degeneracy_diagnostics'] = True
    p['degeneracy_remap_enabled'] = sys.argv[5] == '1'
    if sys.argv[6]:
        p['degeneracy_translation_eigenvalue_threshold'] = float(sys.argv[6])
if sys.argv[7]:
    p.update(yaml.safe_load(sys.argv[7]))
yaml.safe_dump(c, open(sys.argv[2], 'w'))
PY
eval "$(python3 "$HERE/prep_start.py" "$REC" --margin "${START_MARGIN:-0.1}")"
echo "seed=$SEED reg=$REG remap=$REMAP range=$RANGE start sim=$START_SIM offset=$START_OFFSET init=($INIT_X,$INIT_Y,$INIT_Z,yaw $INIT_YAW)" | tee "$OUT/run.txt"
if [ "$SEED" = vio ]; then VIOARGS="vio:=true imu:=false"; else VIOARGS="vio:=false imu:=true"; fi
ros2 launch "$HERE/../launch/localize_bag.launch.py" bag:="$REC/bag" map_pcd:="$MAP" \
  x:=$INIT_X y:=$INIT_Y z:=$INIT_Z yaw:=$INIT_YAW start_offset:=$START_OFFSET rate:=1.0 \
  registration:=$REG out_dir:="$OUT" config:="$CFG" $VIOARGS record_extra:=true > "$OUT/launch.log" 2>&1 || true
EXTRA=""; [ -n "${ZONES:-}" ] && EXTRA="--zones $ZONES"
FL=""; [ -f "$REC/floors.csv" ] && FL="--floors $REC/floors.csv"
"${EVAL_PY:-$WS/.venv-eval/bin/python}" "$HERE/eval_localization.py" "$OUT" "$REC/groundtruth.tum" $FL $EXTRA > "$OUT/eval.txt" 2>&1 || true
cat "$OUT/eval.txt"
