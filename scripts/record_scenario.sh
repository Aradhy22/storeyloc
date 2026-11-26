#!/usr/bin/env bash
# Record one scripted scenario in Gazebo to a rosbag2 (mcap, zstd) plus ground truth.
# usage: scripts/record_scenario.sh <world> <scenario.yaml> <out_dir>
# Outputs: <out_dir>/bag/, groundtruth.tum, floors.csv, record.log
set -uo pipefail
# job control: each background job gets its own process group with default signal
# dispositions (non-interactive bash would start them with SIGINT ignored).
set -m
if [ $# -ne 3 ]; then echo "usage: $0 <world> <scenario.yaml> <out_dir>" >&2; exit 1; fi
WORLD=$1; SCEN=$(readlink -f "$2"); OUT=$(mkdir -p "$3" && readlink -f "$3")
WS=$(cd "$(dirname "$0")/.." && pwd)
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-84}
export GZ_PARTITION=${GZ_PARTITION:-rec}
# loopback-only networking (DDS + gz-transport) so Wi-Fi / IP changes cannot stall recording
source "$WS/scripts/env_localhost.sh"
# ROS setup scripts reference unset vars
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
# optional overlay (e.g. EXTRA_SETUP=$WS/install_sim4/setup.bash for a separately built storeyloc_sim)
[ -n "${EXTRA_SETUP:-}" ] && source "$EXTRA_SETUP"
set -u
[ -f "$SCEN" ] || { echo "scenario not found: $SCEN" >&2; exit 1; }
BJSON="$(ros2 pkg prefix storeyloc_sim)/share/storeyloc_sim/worlds/$WORLD/building.json"
[ -f "$BJSON" ] || { echo "building.json not found: $BJSON" >&2; exit 1; }
rm -rf "$OUT/bag"
LOG="$OUT/record.log"
: > "$LOG"
log() { echo "[$(date +%T)] $*" | tee -a "$LOG"; }

TOPICS="/lidar/points /rgbd/image /rgbd/depth_image /rgbd/camera_info /imu /air_pressure /rig/odom /tf_static /clock /scenario/state"
SIM_PID=""; REC_PID=""; DRV_PID=""

stop_pid() {  # name pid [wait_s]: SIGINT the whole process group (job control => pgid == pid), then SIGKILL
  local name=$1 pid=$2 wait_s=${3:-10}
  [ -n "$pid" ] || return 0
  if kill -0 "$pid" 2>/dev/null || pgrep -g "$pid" >/dev/null 2>&1; then
    log "stopping $name (pgid $pid): SIGINT"
    kill -INT -- "-$pid" 2>/dev/null
    for _ in $(seq $((wait_s * 2))); do pgrep -g "$pid" >/dev/null 2>&1 || break; sleep 0.5; done
    if pgrep -g "$pid" >/dev/null 2>&1; then
      log "$name group still alive after ${wait_s}s: SIGTERM then SIGKILL"
      kill -TERM -- "-$pid" 2>/dev/null; sleep 2
      kill -KILL -- "-$pid" 2>/dev/null
    fi
  fi
  wait "$pid" 2>/dev/null
  return 0
}
# gz sim servers running in this GZ_PARTITION (looks at /proc/<pid>/environ)
gz_in_partition() {
  local pid
  for pid in $(pgrep -f "gz sim" 2>/dev/null); do
    [ "$pid" = "$$" ] && continue
    tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -qx "GZ_PARTITION=$GZ_PARTITION" && echo "$pid"
  done
}
CLEANED=0
cleanup() {
  [ "$CLEANED" = 1 ] && return; CLEANED=1
  stop_pid recorder "$REC_PID" 30
  stop_pid driver "$DRV_PID" 10
  stop_pid sim "$SIM_PID" 15
  # stragglers: gz sim processes in our partition (should not exist; kill by PID)
  local left; left=$(gz_in_partition)
  if [ -n "$left" ]; then
    log "WARNING: leftover gz sim pids: $left -> SIGINT/SIGKILL"
    kill -INT $left 2>/dev/null; sleep 5; kill -KILL $left 2>/dev/null; sleep 1
  fi
  left=$(gz_in_partition)
  if [ -n "$left" ]; then log "ERROR: gz sim still running in partition $GZ_PARTITION: $left"; return 1; fi
  log "cleanup verified: no gz sim left in partition $GZ_PARTITION"
}
trap cleanup EXIT
trap 'log "interrupted"; exit 130' INT TERM

# ---- preflight: refuse to run on a dirty partition / domain
pre=$(gz_in_partition)
if [ -n "$pre" ]; then echo "ERROR: gz sim already running in GZ_PARTITION=$GZ_PARTITION (pids: $pre)" >&2; CLEANED=1; exit 6; fi
nodes=$(timeout 20 ros2 node list --no-daemon 2>/dev/null | grep -v '^$' || true)
if [ -n "$nodes" ]; then echo "ERROR: ROS nodes already visible on ROS_DOMAIN_ID=$ROS_DOMAIN_ID:" >&2; echo "$nodes" >&2; CLEANED=1; exit 7; fi

DUR0=$(ros2 run storeyloc_sim_driver trajectory_info "$SCEN" "$BJSON" 2>/dev/null | awk '/duration_s/{print $2}')
printf 'scenario: %s\nworld: %s\nexpected_duration_s: %s\n' "$SCEN" "$WORLD" "${DUR0:-0}" > "$OUT/meta.yaml"
{ echo "start_time: $(date -Is)"; echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"; echo "GZ_PARTITION=$GZ_PARTITION"
  echo "GZ_IP=${GZ_IP:-}"; echo "ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-}"
  echo "CYCLONEDDS_URI=${CYCLONEDDS_URI:-}"; echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-}"
  echo "EXTRA_SETUP=${EXTRA_SETUP:-}"; echo "record_script_pid=$$"; } > "$OUT/env.txt"
log "world=$WORLD scenario=$SCEN out=$OUT domain=$ROS_DOMAIN_ID partition=$GZ_PARTITION"
ros2 launch storeyloc_sim sim.launch.py world:="$WORLD" headless:=true >"$OUT/sim.log" 2>&1 &
SIM_PID=$!
echo "sim_launch_pid=$SIM_PID" >> "$OUT/env.txt"
log "sim launched pid $SIM_PID; waiting for /clock"
if ! timeout 180 ros2 topic echo --no-daemon --once /clock >/dev/null 2>&1; then
  log "ERROR: /clock never appeared"; exit 2
fi
log "/clock up; starting bag recorder"
ros2 bag record -s mcap --storage-preset-profile zstd_fast -o "$OUT/bag" $TOPICS >"$OUT/bag_record.log" 2>&1 &
REC_PID=$!
echo "recorder_pid=$REC_PID" >> "$OUT/env.txt"
sleep 5   # let subscriptions/discovery settle before motion starts
kill -0 "$REC_PID" 2>/dev/null || { log "ERROR: recorder died"; exit 3; }

log "starting driver"
ros2 launch storeyloc_sim_driver drive.launch.py scenario_file:="$SCEN" building_json:="$BJSON" out_dir:="$OUT" >"$OUT/driver.log" 2>&1 &
DRV_PID=$!
echo "driver_pid=$DRV_PID" >> "$OUT/env.txt"
log "driver pid $DRV_PID; waiting for /scenario/done"
RC=0
DUR=$(ros2 run storeyloc_sim_driver trajectory_info "$SCEN" "$BJSON" 2>/dev/null | awk '/duration_s/{print $2}')
DUR=${DUR:-600}
MAXT=$(awk -v d="$DUR" 'BEGIN{printf "%d", d + 120}')
log "scenario duration $DUR s; watchdog: abort after $MAXT s total or 30 s without bag growth"
ros2 topic echo --no-daemon --once --qos-durability transient_local --qos-reliability reliable /scenario/done >/dev/null 2>&1 &
DONE_PID=$!
T0=$SECONDS; LAST_SZ=-1; LAST_GROW=$SECONDS
while kill -0 "$DONE_PID" 2>/dev/null; do
  sleep 2
  sz=$(du -sb "$OUT/bag" 2>/dev/null | cut -f1)
  if [ "${sz:-0}" != "$LAST_SZ" ]; then LAST_SZ=${sz:-0}; LAST_GROW=$SECONDS; fi
  if [ $((SECONDS - LAST_GROW)) -gt 30 ]; then log "ERROR: watchdog: bag has not grown for 30 s (size $LAST_SZ)"; RC=9; break; fi
  if [ $((SECONDS - T0)) -gt "$MAXT" ]; then log "ERROR: watchdog: runtime exceeded ${MAXT}s"; RC=10; break; fi
done
if [ "$RC" = 0 ]; then
  if wait "$DONE_PID"; then log "/scenario/done received"; else log "ERROR: /scenario/done wait failed"; RC=4; fi
else
  stop_pid done-wait "$DONE_PID" 3
fi
sleep 2
cleanup || RC=8
for f in groundtruth.tum floors.csv; do [ -s "$OUT/$f" ] || { log "ERROR: missing $f"; RC=5; }; done
log "bag size: $(du -sh "$OUT/bag" 2>/dev/null | cut -f1)"
log "finished rc=$RC"
exit $RC
