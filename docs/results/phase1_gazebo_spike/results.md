# Gazebo Harmonic (gz sim 8.15.0) feasibility spike - raw results
Files: world.sdf (final), bridge.yaml, recorder.py, ride.csv (final ride), analyze.py/analysis.txt, hz3/ + hz_final.txt,
lidar_check.py, lidar_bottom.txt, lidar_top.txt, goto_top.py, start_gz.sh, start_bridge.sh, server.log, bridge.log
Superseded: world_v1_tuning_bad.sdf/ride_v1_bad.csv, world_v2_spike_at_decel.sdf/ride_v2.csv

Elevator: gz-sim-elevator-system EXISTS (libgz-sim8-elevator-system.so) but is only usable with the Fuel "Elevator" model
(fixed 8.6 m, 4 floors, doors; plugin config not in the SDF). Not suitable -> used prismatic joint + JointPositionController
on /elevator/cmd_pos (bridged from ROS std_msgs/Float64), setpoint = min-jerk ramp, 12 s per leg, published at 250 Hz.
Server log: 0 "[Err" lines; only SDF warnings for <gz_frame_id> (unknown to schema, harmless) and libEGL dri2 warnings.

## Rates (ros2 topic hz --wall-time, 16 s, all 8 measured simultaneously, final world)
| sensor | gz topic | ROS topic | type | Hz |
| lidar | /lidar/points (/lidar = LaserScan too) | /lidar/points | PointCloud2 | 9.899 |
| rgbd rgb | /rgbd/image | /rgbd/image | Image | 15.010 |
| rgbd depth | /rgbd/depth_image | /rgbd/depth_image | Image | 15.009 |
| camera_info | /rgbd/camera_info | /rgbd/camera_info | CameraInfo | 15.019 |
| imu | /imu | /imu | Imu | 198.111 (ride recorder with gz stamps: exactly 200.00) |
| baro | /air_pressure | /air_pressure | FluidPressure | 19.814 (recorder: 20.00) |
| GT odom | /rig/odom | /rig/odom | Odometry | 49.506 (set 50) |
| GT pose | /model/rig/pose | /model/rig/pose | PoseStamped | 49.505 |
## Load (all sensors on)
RTF (/stats, 3 samples): 0.99995, 1.00003, 0.99872
GPU mem used: 796 MiB with sim running (668 MiB before launch, 664 after kill => ~130 MiB for gz); GPU util 39% (sampled once)
gz process CPU (top, 3 samples, 100% = 1 core): 81.8, 75.7, 73.8 ; RSS ~1.0 GB
## Ride (ride.csv; analysis.txt) - final world
rest windows 7 s long, std from those windows
| | GT z (rig, m) | pressure mean (Pa) | pressure std (Pa) |
| bottom | 0.1487 | 101321.935 | 0.959 (n=140) |
| top | 3.6520 | 101279.948 | 1.165 (n=120) |
| back at bottom | 0.1485 | 101322.148 | 1.020 (n=120) |
GT dz = 3.5034 m ; dP = 41.987 Pa ; implied dh std-atmosphere = 3.4963 m (err -0.007 vs GT) ; hypsometric T=288.15 = 3.4959 m
configured baro noise stddev = 1.0 Pa (measured 0.87-1.17).
IMU az rest 9.7997 (std 0.0100, configured 0.01). During ramps min/max: up_accel 9.635/10.422, up_decel 9.387/10.300,
down_accel 9.088/10.094, down_decel 9.370/10.158 -> accel/decel phases visible; corr(smoothed imu_az, GT accel)=0.975.
Smoothness: GT z jitter (resid vs 0.5 s moving average) std 0.74 mm, max 2.2 mm; peak |v| 0.569 m/s; platform tracking error
vs cmd -0.055..+0.059 m (damping lag); rig stays on platform, no fall-through, returns to 0.1485 (start 0.1487).
Earlier tuning problems (see superseded files): v1 P40000/D12000 gave IMU free-fall spikes (0 and 455 m/s2) from derivative kick on
50 Hz setpoint steps; v2 hit joint limit with overshoot -> one spike of 104 m/s2 at decel. Fixed with D=0, joint damping 3000,
I=300, limits -0.02..3.52, platform gravity=false (counterweight), setpoints at 250 Hz.
## Lidar (one frame each)
frame rig/base/lidar, 1800x32 = 57600 points, point_step 32, fields x,y,z (FLOAT32), intensity (FLOAT32), ring (UINT16); is_dense False
bottom: valid(finite)=48622, 32 rings, range 0.77..23.86 m, hits floor (z~-0.4) and ceiling/upper slab underside (z~2.9)
top (rig at z=3.65): valid=32811, 24 rings, range 0.76..16.23 m, floor + upper-floor walls/boxes; no ceiling returns (open above)
intensity is 0.0 for all points (no laser_retro set) - needs retro/material setup if intensity is wanted.
