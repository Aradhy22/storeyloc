#!/usr/bin/env bash
# Reproduces every Phase 2 localization run (docs/results/phase2.md). ~50 min at rate 1.0.
# Needs: data/sim/three_floor_identical/s01 (test run), the s05 maps in data/maps (see phase2.md "Reproduce").
set -eo pipefail
cd "$(dirname "$0")/../../../.."
set +u; source /opt/ros/jazzy/setup.bash; source install/setup.bash; source scripts/env_localhost.sh; set -u
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}
P=src/storeyloc_localization/scripts; REC=data/sim/three_floor_identical/s01
MAP_A=data/maps/s05_strataslam_floor0_world.pcd; MAP_B=data/maps/s05_oracle_floor0.pcd
T=data/maps/s05_lidar_imu_baro_T_world_map_umeyama.txt
# 1) main matrix: map x registration x imu
for m in A B; do
  [ $m = A ] && MAP=$MAP_A || MAP=$MAP_B
  for reg in NDT_OMP SMALL_GICP; do for imu in false true; do
    O=data/results/phase2/${m}_${reg}_${imu}; echo "=== $O $(date +%T)"
    $P/run_localization.sh $REC $MAP $O $imu $reg 1.0 > $O.log 2>&1
  done; done
done
# 2) the same map served by the C++ map server on /map (StrataSLAM map frame, not world)
ros2 run storeyloc_map_server map_server --ros-args -p map_dir:=data/maps/s05_lidar_imu_baro -p frame_source:=fused \
  -p map_frame:=map -p voxel_leaf:=0.1 > data/results/phase2/mapserver.log 2>&1 &
MS=$!; sleep 4
$P/phase2/localize_with_offset.sh A_mapserver_SMALL_GICP_true TOPIC 0 0 0 true SMALL_GICP $T
kill -INT $MS; sleep 2; pkill -INT -P $MS 2>/dev/null || true
# 3) wrong initial pose
for m in A B; do
  [ $m = A ] && MAP=$MAP_A || MAP=$MAP_B
  $P/phase2/localize_with_offset.sh robust_${m}_small $MAP 0.5 -0.3 10 true SMALL_GICP
  $P/phase2/localize_with_offset.sh robust_${m}_large $MAP 1.0 1.0 25 true SMALL_GICP
done
python3 $P/phase2/convergence.py
.venv-eval/bin/python $P/aggregate_phase2.py --help >/dev/null && echo "now run aggregate_phase2.py (see its --help) for the tables/plots"
