# Phase 1: StrataSLAM (upstream, unmodified) on the 3-floor Gazebo tour (s04)

All numbers below are real outputs of the runs described here. Nothing was tuned after seeing results (one run per profile; the
mapping is deterministic in `bag:=` mode).

## Data and preprocessing
- Source: `data/sim/three_floor_identical/s04/` (bag, `groundtruth.tum`, `floors.csv`), read only.
- The first ~8 s contain IMU spikes, so StrataSLAM runs on `data/sim/three_floor_identical/s04_trimmed/bag`, made with
  `scripts/trim_bag.py`: header stamp >= 10.0 s sim time; `/rig/odom` (ground truth), `/clock` and `/scenario/state` dropped;
  record time := header stamp.
- **Camera frame.** StrataSLAM reads sensor mountings only from TF and treats the image frame as an optical frame
  (x right, y down, z forward). Our images are in `camera_link` (x fwd, y left, z up) with identity rotation in `/tf_static`.
  The trimmed bag therefore carries a rewritten `/tf_static`: `base_link->camera_link` = t (0.2, 0, 0.1), quaternion
  (x,y,z,w) = (-0.5, 0.5, -0.5, 0.5). lidar_link and imu_link are unchanged. Note: the lidar-only run does not use the camera
  extrinsic at all. The camera extrinsic was checked only through the rotation matrix in the script (assert), and the run with
  camera did not degrade the trajectory, but a visual-tracking-specific check was not done (odometry came from the LiDAR in both runs).

## Commands
```bash
source install/setup.bash; export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 docs/results/phase1_strataslam/scripts/trim_bag.py data/sim/three_floor_identical/s04/bag data/sim/three_floor_identical/s04_trimmed/bag 10.0
strataslam doctor config/strataslam/<profile>.yaml --bag data/sim/three_floor_identical/s04_trimmed/bag   # both: all checks OK, exit 0
/usr/bin/time -v ros2 launch strataslam_ros strataslam.launch.py profile:=$PWD/config/strataslam/<profile>.yaml \
    bag:=$PWD/data/sim/three_floor_identical/s04_trimmed/bag viewer:=false
strataslam fuse data/maps/<run>
python3 docs/results/phase1_strataslam/scripts/eval_run.py data/maps/<run> data/sim/three_floor_identical/s04 docs/results/phase1_strataslam/traj
.venv-eval/bin/evo_ape tum groundtruth.tum traj/<run>_<saved|fused>.tum -a --t_max_diff 0.02 --save_plot ... --save_results ...
.venv-eval/bin/evo_rpe tum groundtruth.tum traj/<run>_<saved|fused>.tum -a --t_max_diff 0.02 -d 1 -u m --save_plot ... --save_results ...
```
(`<profile>` = `gazebo_lidar_imu_baro` / `gazebo_lidar_camera_imu_baro`; `<run>` = `lidar_imu_baro` / `lidar_camera_imu_baro`.)
Profiles: `config/strataslam/gazebo_lidar_imu_baro.yaml`, `config/strataslam/gazebo_lidar_camera_imu_baro.yaml` (each lists every change
vs the upstream template; IMU densities = SDF sigma / sqrt(200 Hz): accel 7.07e-4, gyro 1.41e-5). Maps: `data/maps/<run>/`, logs and
`/usr/bin/time` output: `data/maps/logs/`.

## Trajectory used for ATE/RPE
`strataslam eval` is not usable as is: it ignores each floor's placement when the map is not fused (reports ATE 9.5 m, meaningless),
and its `floors.csv` parser rejects our `segment_type` column. We instead put every keyframe (`floor_k/keyframes.csv`, floor frame)
into the map frame with either
- **saved**: the `placement` of each floor in `floor_k/metadata.yaml` (what the live system had when it saved), or
- **fused**: `strataslam fuse` output (`fused/floor_transforms.yaml`, offline refinement of the floor placements).

Keyframes are matched to GT by time (all 531/532 within 0.02 s), SE3 alignment without scale (`-a`), ATE translation part,
RPE translation, 1 m delta, consecutive pairs. Poses are keyframes (about every 0.25 m or 10 deg), not every scan.

## Results

| | LiDAR+IMU+baro | LiDAR+camera+IMU+baro |
|---|---|---|
| ATE RMSE / mean / max, saved placements (m) | 0.583 / 0.545 / 0.973 | 1.216 / 1.147 / 1.576 |
| ATE RMSE / mean / max, **fused** (m) | 0.312 / 0.290 / 0.573 | 0.314 / 0.293 / 0.577 |
| RPE (1 m) RMSE / mean / max, saved (m) | 0.172 / 0.046 / 1.246 | 0.340 / 0.076 / 2.698 |
| RPE (1 m) RMSE / mean / max, fused (m) | 0.092 / 0.033 / 0.695 | 0.102 / 0.036 / 0.725 |
| Keyframes | 531 | 532 |
| Floors created | 3 (ids 0,1,2) | 3 (ids 0,1,2) |
| Floor-id -> true floor (majority) | 0->0, 1->1, 2->2 | 0->0, 1->1, 2->2 |
| Keyframe floor accuracy (all / outside transitions) | 99.62 % / 100 % | 99.62 % / 100 % |
| Loop closures accepted | 38 | 36 |
| Wall time (bag processing, offline, 276 s of data) | 20.6 s | 48.0 s |
| CPU (user+sys, % of one core) | 128 s, 623 % | 211 s, 439 % |
| Peak RSS | 136 MB | 681 MB |

The mean ATE is nearly equal to the RMSE with a floor at ~0.24 m (saved) / 0.08 m (fused): a large part is a systematic offset,
mainly the floor-height errors listed below, not random drift.

### Transitions (sim time of the bag; both runs identical in type and times)

| Truth (floors.csv) | Detected | Keyframes before -> after | dz estimated vs true |
|---|---|---|---|
| stairs 0->1, in transition 71.5-109.1 s | **elevator** 0->1 (wrong type) | 86.1 s -> 106.7 s | 2.994 m vs 3.5 m (0.5 m too small) |
| elevator 1->2, in cabin 178.7-191.8 s | elevator 1->2 (correct) | 181.7 s -> 196.5 s | 3.435 m vs 3.5 m |
| elevator 2->0, in cabin 247.3-260.4 s | elevator 2->0 (correct) | 249.5 s -> 265.7 s | -6.990 m (camera run -6.986) vs -7.0 m |

Timing is the keyframe before/after the transition, so it is only bracketing (keyframes are 0.4-1 s apart and there are none in the
cabin or on the stairs where the tracking is lost); the truth start times (71.5, 178.7, 247.3 s) lie around/before the "before"
keyframe for the stairs because the first part of the stair climb was still tracked as floor 0. Note the truth "109 / 192 / 260 s"
are the segment ends; the detected "after" times (106.7 / 196.5 / 265.7 s) are within 2.4 s / 4.7 s / 5.3 s of them.

### Return to floor 0
The final elevator ride was reported as **2->0**: StrataSLAM recognised floor 0 again as the same floor (no 4th floor was created),
even though all floors are identical. Floor 0 holds 224-225 keyframes (the start loop plus the final walk); the confusion matrix
(`traj/*_floors.json`) shows 0 mis-assigned keyframes there. 2 keyframes of floor id 1 fall on true floor 0 (the stairs start).

## Plots and raw results
`evo/<run>_<saved|fused>_{ape,rpe}.pdf` and `.zip` (evo result archives); trajectories `traj/*.tum`; floor statistics
`traj/*_floors.json`.

## What went wrong / caveats
- **Stairs were classified as an elevator** (both runs) and the height gain underestimated by 0.5 m (2.99 vs 3.5 m): the LiDAR
  odometry did not see the climb ("height change not seen by the odometry", barometer-based elevator logic took over). This is the
  main error source: the fused ATE of ~0.31 m is dominated by it. I did not investigate why the stairs were missed (hypothesis only, untested: the
  LiDAR geometry on the stairs is degenerate); it is a finding, not tuned away.
- The camera did not help: the odometry is LiDAR-driven (`odometry_from: auto`), the camera only adds loop closures and colours.
  Saved-placement ATE is worse with camera (1.22 vs 0.58 m) while fused ATE is the same (0.31 m): the difference is in the
  online floor placement of floors 1/2 (different loop closures), not in the tracking itself. One run each, so no statement about
  statistical significance. The camera run is 2.3x slower in wall time and 5x the memory.
- ATE is at keyframes only, with SE3 alignment over the whole 3-floor trajectory (strong alignment freedom helps all numbers a bit).
  RPE max values come from the keyframe pairs that straddle the transitions (no keyframes during stairs/elevator).
- Wall time is the offline `bag:=` mode (faster than real time, 276 s of data), measured with `/usr/bin/time -v` on a 16-core laptop
  with nothing else heavy running; CPU is the sum of all threads.
- The trimmed bag is uncompressed (11 GB) and drops the first 10 s; the reference ground truth is therefore evaluated only from
  10 s on. The `/tf_static` camera rotation was rewritten (see above); the original bag is untouched.
- `strataslam eval` was not used for the numbers (see above). The `strataslam doctor` check ran clean (exit 0) on the trimmed bag; on the
  original bag it would pass the TF check but cannot detect the non-optical camera frame.
- `evo` installed in `.venv-eval/` (added to `.gitignore`); pip printed unrelated warnings about ROS packages needing setuptools/typeguard.
