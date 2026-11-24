#!/usr/bin/env bash
# Localize a recording with an (optionally offset) initial pose and an optional map->world transform, then evaluate.
# usage: localize_with_offset.sh <out_name> <map.pcd|TOPIC> <dx> <dy> <dyaw_deg> <imu> <NDT_OMP|SMALL_GICP> [T_world_map.txt|identity]
# TOPIC = take the map from /map (start storeyloc_map_server first). Env: REC (default s01), OUT_ROOT (default data/results/phase2).
set -eo pipefail
cd "$(dirname "$0")/../../../.."
set +u; source /opt/ros/jazzy/setup.bash; source install/setup.bash; source scripts/env_localhost.sh; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
REC=${REC:-data/sim/three_floor_identical/s01}; NAME=$1; MAP=$2; DX=$3; DY=$4; DYAW=$5; IMU=$6; REG=$7; M2W=${8:-identity}
OUT=${OUT_ROOT:-data/results/phase2}/$NAME; mkdir -p "$OUT"
eval "$(python3 src/storeyloc_localization/scripts/prep_start.py $REC)"
read X Y Z YAW <<<$(python3 - <<PY
import numpy as np,math
x,y,z,yaw=$INIT_X,$INIT_Y,$INIT_Z,$INIT_YAW
x+=$DX;y+=$DY;yaw+=math.radians($DYAW)
m="$M2W"
if m!="identity":
    T=np.loadtxt(m).reshape(4,4); Ti=np.linalg.inv(T)
    p=Ti@np.array([x,y,z,1]); x,y,z=p[:3]
    yaw=yaw-math.atan2(T[1,0],T[0,0])
print(x,y,z,yaw)
PY
)
echo "init $X $Y $Z $YAW"
if [ "$MAP" = TOPIC ]; then MA="use_map_topic:=true play_delay:=6"; else MA="map_pcd:=$MAP"; fi
ros2 launch storeyloc_localization localize_bag.launch.py bag:=$REC/bag $MA x:=$X y:=$Y z:=$Z yaw:=$YAW \
  start_offset:=$START_OFFSET rate:=1.0 imu:=$IMU registration:=$REG out_dir:=$OUT > $OUT/launch.log 2>&1 || true
.venv-eval/bin/python src/storeyloc_localization/scripts/eval_localization.py $OUT $REC/groundtruth.tum --floors $REC/floors.csv \
  --zones src/storeyloc_sim/worlds/three_floor_identical/building.json --map_to_world $M2W
