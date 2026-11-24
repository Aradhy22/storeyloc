#!/usr/bin/env bash
# Live localization replay in RViz: map + live scan at the estimated pose + estimated vs ground-truth path + error.
# usage: view_localization.sh <recording_dir> <map.pcd> [imu=true|false] [NDT_OMP|SMALL_GICP] [rate=1.0]
# Ground truth is shown for comparison only; the localizer never receives it (bag allow-list: /clock /lidar/points /imu).
# Env: ROS_DOMAIN_ID (default 42). Closing RViz stops everything.
set -eo pipefail
REC=$(realpath "$1"); MAP=$(realpath "$2"); IMU=${3:-true}; REG=${4:-NDT_OMP}; RATE=${5:-1.0}
HERE=$(cd "$(dirname "$0")" && pwd); WS=$(cd "$HERE/../../.." && pwd)
set +u; source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"; source "$WS/scripts/env_localhost.sh"; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
OUT=$(mktemp -d /tmp/storeyloc_view.XXXXXX)
eval "$(python3 "$HERE/prep_start.py" "$REC")"
echo "start sim=$START_SIM init=($INIT_X,$INIT_Y,yaw $INIT_YAW)  domain=$ROS_DOMAIN_ID  logs=$OUT"
set -m
python3 "$HERE/viz_localization.py" "$MAP" "$REC/groundtruth.tum" > "$OUT/viz.log" 2>&1 & VIZ=$!
RVIZ_CFG="$WS/src/storeyloc_localization/rviz/localization.rviz"
rviz2 -d "$RVIZ_CFG" --ros-args -p use_sim_time:=true > "$OUT/rviz.log" 2>&1 & RVIZ=$!
sleep 4
ros2 launch storeyloc_localization localize_bag.launch.py bag:="$REC/bag" map_pcd:="$MAP" \
  x:=$INIT_X y:=$INIT_Y z:=$INIT_Z yaw:=$INIT_YAW start_offset:=$START_OFFSET rate:=$RATE imu:=$IMU \
  registration:=$REG out_dir:="$OUT" play_delay:=3.0 tail_sec:=2.0 > "$OUT/launch.log" 2>&1 & LOC=$!
echo "rviz pid $RVIZ, viz pid $VIZ, localizer launch pid $LOC"
wait $RVIZ || true
for p in $LOC $VIZ; do kill -INT -- -"$p" 2>/dev/null || true; done
sleep 2
for p in $LOC $VIZ; do kill -KILL -- -"$p" 2>/dev/null || true; done
echo "stopped"
