#!/bin/bash
# like run_map.sh but uses the patched build (install_p3). usage: run_map_p3.sh <profile.yaml> <s02|s04> <map_dir>
W=$(cd "$(dirname "$0")/../../../.." && pwd)
source /opt/ros/jazzy/setup.bash; source $W/install_p3b/setup.bash; source $W/scripts/env_localhost.sh; export ROS_DOMAIN_ID=87
timeout 400 ros2 launch strataslam_ros strataslam.launch.py profile:=$1 bag:=$W/data/sim/p3_trim/$2_trimmed/bag viewer:=false > $W/data/results/phase3/t1/$(basename $3).log 2>&1
strataslam fuse $3 >> $W/data/results/phase3/t1/$(basename $3).log 2>&1
echo done $3
