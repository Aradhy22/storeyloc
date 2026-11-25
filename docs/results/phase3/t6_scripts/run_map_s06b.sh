#!/bin/bash
# Rebuild the s06 map: trim at route start + 1 s, final patched StrataSLAM (install_p3b), fuse. usage: run_map_s06b.sh
W=$(cd "$(dirname "$0")/../../../.." && pwd)
source /opt/ros/jazzy/setup.bash; source $W/install_p3b/setup.bash; source $W/scripts/env_localhost.sh; export ROS_DOMAIN_ID=87
S=$(date +%s)
[ -d $W/data/sim/p3_trim/s06b_trimmed/bag ] || python3 $W/docs/results/phase3/t6_scripts/trim_bag_route.py $W/data/sim/three_floor_identical/s06/bag $W/data/sim/p3_trim/s06b_trimmed/bag 1.0
L=$W/data/results/phase3/t6/p3_s06b.log
timeout 1800 ros2 launch strataslam_ros strataslam.launch.py profile:=$W/config/strataslam/gazebo_lidar_imu_baro_v2_s06b.yaml bag:=$W/data/sim/p3_trim/s06b_trimmed/bag viewer:=false > $L 2>&1
strataslam fuse $W/data/maps/p3_s06b >> $L 2>&1
echo "wall_seconds $(( $(date +%s)-S ))" >> $L
echo done
