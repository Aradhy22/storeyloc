# storeyloc_viz

RViz2 visualisation for the storeyloc simulation and for recorded bags.

Contents:
- `odom_to_tf` node: `/rig/odom` -> TF `world`->`base_link`, `/rig/path`, `/rig/height`
  (Float32, z) and `/rig/label` (text marker "floor N", plus " — stairs"/" — elevator"
  while `/scenario/state` reports `in_transition`). Parameters: `parent_frame` (world),
  `child_frame` (base_link), `path_min_spacing` (0.05 m), `path_max_length` (20000),
  `label_height` (1.5 m).
- `rviz/storeyloc.rviz`: Fixed Frame `world`, grid, TF, accumulated lidar (decay 60 s,
  coloured by Z), live-scan lidar (disabled), path, odometry arrow, floor label, RGB image
  panel, depth image panel (disabled).

Build:

    cd ~/major_slam_ws
    source /opt/ros/jazzy/setup.bash
    colcon build --packages-select storeyloc_viz
    source install/setup.bash

## Live simulation

Use the same ROS_DOMAIN_ID in every terminal (pick any free number, e.g. 42).

Terminal 1:

    export ROS_DOMAIN_ID=42
    source ~/major_slam_ws/install/setup.bash
    ros2 launch storeyloc_sim sim.launch.py headless:=true

Terminal 2:

    export ROS_DOMAIN_ID=42
    source ~/major_slam_ws/install/setup.bash
    ros2 launch storeyloc_viz view_sim.launch.py

## Replay a recording

The bags contain `/clock` and `/tf_static`, so they are played without `--clock`
and all nodes use `use_sim_time`. Use a ROS_DOMAIN_ID that no live simulation uses.

    export ROS_DOMAIN_ID=42
    source ~/major_slam_ws/install/setup.bash
    ros2 launch storeyloc_viz replay.launch.py \
      bag:=$HOME/major_slam_ws/data/sim/three_floor_identical/s02/bag rate:=1.0

Options: `bag_has_clock:=false` (play with `--clock` for a bag lacking /clock),
`static_tf:=true` (publish base_link->lidar/camera/imu static TFs if the bag lacks them).

The accumulated cloud decays after 60 s of sim time, so lower rates look better on a
slow machine. Enable "Lidar (live scan)" and disable the accumulated one to see only the
current scan; enable "Depth image" for the depth panel.
