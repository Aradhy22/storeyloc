# storeyloc_vio

Visual-inertial odometry: IMU + RGB-D visual odometry (`storeyloc_vo`) fused by the robocentric ESKF (ported from
Stereo-inertial-slam, MIT, see `THIRD_PARTY_NOTICES.md`).

| Part | What |
|---|---|
| `storeyloc_vio::Eskf` | 18-state error-state filter, relative-pose updates (`include/storeyloc_vio/eskf.hpp`) |
| `storeyloc_vio::VioPipeline` | shared core (Eigen only): IMU buffer, static initialisation, VO -> ESKF conversion, LOST handling, odometry + covariance output (`vio_pipeline.hpp`) |
| `vio_node` | ROS 2 node: `/imu`, `/rgbd/image`, `/rgbd/depth_image`, `/rgbd/camera_info`, `/tf_static` -> `/vio/odom`, TF odom->base_link, `/vio/diagnostics` |
| `vio_bag_tool` | offline tool on a bag directory (no ROS graph), writes `vio_traj.tum`, `vio_stats.csv`, `meta.json` |
| `scripts/eval_vio.py` | evaluation with evo (ATE/RPE, biases, dropouts, LOST stretches, consistency) |

## Frames and conventions

* ESKF body = IMU frame. Odometry is published for `base_link` (lever arm from `/tf_static`). `odom` = gravity-aligned
  start frame (yaw 0 of the IMU at initialisation), `base_link` at the origin at the start.
* Camera: the VO works in the OPTICAL frame (x right, y down, z forward). `/tf_static` base_link->camera_link has an
  identity rotation in the original recordings (pixels still follow the optical convention) and the optical quaternion
  `(-0.5, 0.5, -0.5, 0.5)` in the `p3_trim` bags. `optical_mode:=auto` applies `R_link_opt = [[0,0,1],[-1,0,0],[0,-1,0]]`
  only if the tf rotation is identity and logs which case it found; `apply` / `none` override (`storeyloc_vo/camera_extrinsics.hpp`).
* VO covariance is `[translation; rotation]`, right perturbation; the ESKF wants `[rotation; position]` with the
  position error additive in the previous frame (`e = R rho`): `voCovToEskf`. Sensor -> body: `sensorDeltaToBody`.

## LOST / reference-frame handling

The VO delta of a frame is relative to its *anchor*: the last non-LOST frame (a LOST frame holds the pose), or the LOST
frame on which the VO re-initialised its keyframe. The pipeline shifts the ESKF reference on every non-LOST frame
(also rejected / skipped ones), on re-initialisation frames and on chain starts, **not** on other LOST frames: the next
measurement then spans exactly `[anchor, now]` and the IMU bridges the gap. LOST frames still output the predicted pose.
A camera outage is modelled as LOST frames followed by a chain start (VO reset): the first frame afterwards only becomes
the reference.

## Initialisation

Waits for a still IMU window (`init_window_s`, default 1 s; accel |a| variance, gyro mean and rms limits from
`EskfConfig`). Gravity direction and gyro bias come from the window; `|g|` of the nominal state is set to the window's
mean `|a|` (otherwise an accelerometer bias makes the nominal state "fall" at rest). If no still window is found within
`init_timeout_s` the pipeline fails loudly (FATAL log, ERROR diagnostics, node exits with code 2, tool exit code 3).

## Profiles

**Read this before using `sim_rig` numbers.** The accelerometer vibration on body x (50 Hz and 100 Hz lines, correlated with
motion; std about 1.6 m/s^2 during c01 cruise, about 0.73 on s01) is a **simulation artifact of the gantry rig / driver**, not
something a real IMU on a robot would show. The `sim_rig` profile's x50 accelerometer noise on the x axis therefore
effectively discards the along-track accelerometer information, so the IMU-bridging numbers (outage and VO-LOST error,
mostly along-track) are likely **pessimistic** compared with a real IMU. Do not carry this profile over to real data.

`profile:=default` is generic. `profile:=sim_rig` (`config/vio_sim_rig.yaml`) is tuned on `long_corridor/c01` only:
accelerometer noise x 50 on the body x axis (the simulator rig vibrates along its travel axis), VO covariance x 0.4, and a
constant-bias IMU model (4 s init window, gyro bias walk 2e-6, gyro-bias prior std from the window statistics instead of the generic 1e-3 floor).

## Run

```
ros2 launch storeyloc_vio vio.launch.py use_sim_time:=true profile:=sim_rig
vio_bag_tool <bag_dir> <out_dir> [--gt groundtruth.tum] [--start s] [--duration s] [--vo-dropout t0:dur,...] [--profile sim_rig] [--param k=v]
# --gt is opt-in (no auto-discovery): with it the trajectory is anchored at the GT pose of the first output frame and frames
# outside the GT time range are skipped; --duration without --start counts from the first processed frame.
.venv-eval/bin/python scripts/eval_vio.py <groundtruth.tum> <vio_dir> [--vo-dir <vo_bag_tool dir>] [--baseline-dir <dir>]
```

## Known limitations

* **The chained pose covariance is optimistic; consumers should inflate it.** It sums the per-frame ESKF delta covariances as
  if independent; consecutive deltas share velocity/bias errors and VO errors are time-correlated. Measured: NEES (6 dof)
  of 1 s pose-delta windows on c01 has median 20.5 against 5.35 expected (s01 / s05: 6.1 / 6.3, close to calibrated in the
  median); the unit tests' final position NEES over a 40 s synthetic chain is 54-326 (mean 171 of 5 seeds) against 3 expected.
* Output is produced at the camera rate only (the IMU is consumed lazily up to each frame stamp).
* No absolute reference: global drift is that of the VO (heading drift), the IMU only bridges and smooths.
