#!/bin/bash
# usage: run_map.sh <profile.yaml> <seq s02|s04> <map_dir>   (env must be sourced, ROS_DOMAIN_ID=87)
W=$(cd "$(dirname "$0")/../../../.." && pwd)
timeout 300 ros2 launch strataslam_ros strataslam.launch.py profile:=$1 bag:=$W/data/sim/p3_trim/$2_trimmed/bag viewer:=false > $W/data/results/phase3/t1/$(basename $3).log 2>&1
strataslam fuse $3 >> $W/data/results/phase3/t1/$(basename $3).log 2>&1
echo done $3
