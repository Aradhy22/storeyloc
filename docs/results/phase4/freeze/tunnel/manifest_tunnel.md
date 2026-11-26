# Freeze: held-out tunnel (t02) and corridor (c02) evaluation, Phase 4

Frozen 2026-11-26 02:34 IST before any held-out run. Nothing has been run on t02, c02 or s10 (the files were only
hashed: sha256 reads bytes, it runs no localizer). The t02 hashes equal the recorder's own `data/sim/long_tunnel/t02/SHA256SUMS`
(checked with `sha256sum -c`). c02 has no SHA256SUMS; its hashes are recorded here for the first time.

- Manifest: `data/results/phase4/heldout/freeze/manifest_tunnel.sha256` (40 entries, paths relative to the workspace root)
- Manifest sha256: `057fd6784ca610a949e71b4d878075fdfbd526b16a12e4ff6a1ffeaa88c6c81a`
- Driver: `data/results/phase4/heldout/run_tunnel_heldout.sh` (verifies the manifest, then runs the list below; it is itself in the manifest)
- Regenerate/verify: `bash data/results/phase4/heldout/freeze/make_manifest_tunnel.sh` (do NOT regenerate after sign-off; verify with
  `sha256sum -c data/results/phase4/heldout/freeze/manifest_tunnel.sha256` from the workspace root)

## What is frozen (all in the manifest)
(a) inputs: t02 bag mcap + metadata, groundtruth.tum, floors.csv, meta.yaml, SHA256SUMS; c02 bag mcap + metadata, groundtruth.tum,
floors.csv, meta.yaml; survey maps `data/maps/long_tunnel_survey/map.pcd` and `data/maps/long_corridor_survey/map.pcd`.
(b) code and configuration: `storeyloc.repos` (upstream pins; lidar_localization_ros2 at a1d56ecb), patch
`patches/lidar_localization_ros2/0001-*.patch`, the binaries actually used (`install_ll6` lidar_localization_node and
liblidar_localization_component.so; `install_vio5` vio_node, libstoreyloc_vio.a, libstoreyloc_vo.a, vio.launch.py; vio_node links
the VIO/VO libraries statically), `src/storeyloc_vio/config/vio_sim_rig.yaml` (profile sim_rig, tuned on c01 only), the localization
launch and params (`localize_bag.launch.py`, `lidar_localization_sim.yaml`), the runner/scoring/recording scripts (run_fusion_variant.sh,
score_fusion.py, aggregate_repeats.py, record_extra.py, tf_static_from_bag.py, prep_start.py, eval_localization.py, record_tum.py in src and
install), the DDS/loopback environment (env_localhost.sh, cyclonedds/fastdds xml), the zone files (building.json of both worlds) and the driver.
Not hashed (stated for completeness): system packages (ros-jazzy-small-gicp-vendor 2.1.0-1noble.20260309.122135, ros-jazzy-tf2-ros 0.36.23),
the eval virtualenv `.venv-eval` (evo v1.38.1) and the Python/ROS runtime.

Frozen parameters (nothing is tuned on held-out data): degeneracy translation eigenvalue threshold 2.0 (per-inlier normalised, 1/m^2; chosen on
c01 dev, unchanged for t01), rotation threshold 0 (never flagged), remap off except in F2, covariance std 5 m, voxel/NDT/GICP settings from
`lidar_localization_sim.yaml`, initial pose = ground truth at the start of playback (0.1 s after the end of the settle segment), same map, same
start and same `scan_max_range` inside each comparison.

## Planned held-out runs (one replay at a time, ROS_DOMAIN_ID 93)
| Recording | scan_max_range | Configs | Repeats |
|---|---|---|---|
| t02 (300 m tunnel, bare for abs(x)<145) | 100 | L1 NDT_OMP + IMU preintegration; L2 SMALL_GICP + IMU; F1 SMALL_GICP + VIO seed; F2 SMALL_GICP + VIO seed + remap | 3 each (12 runs, rounds interleaved) |
| c02 (100 m corridor) | 30 and 100 | L1, L2, F2 | 1 each (6 runs) |

L = LiDAR-only (IMU preintegration seed), F = VIO-seeded (odom->base_link TF seed, IMU preintegration off). Seed mechanism, verified in the T6b
report: seed = last accepted pose * (odom_acc^-1 * odom_now).

Metrics (all from `score_fusion.py`): ATE all, ATE in the degenerate stretch (t02 abs(x)<50, c02 abs(x)<20), max error, lost fraction (bridged) and
strict lost fraction (per scan), longest gap without a pose, coverage; plus degeneracy flag fractions, remap amounts, seed sources, and the VIO-alone reference
taken from the F2 run (spread over the F1/F2 runs reported). t02 repeats are aggregated as mean / min / max by `aggregate_repeats.py`.

**Done-check, fixed in advance:** the mean ATE (all poses, absolute, no alignment) of F2 over its 3 t02 runs is lower than the mean ATE of the best
LiDAR-only config on t02 (the lower of the L1 and L2 means). F1 and the VIO-alone line are reported but are not LiDAR-only baselines. c02 is reported
without a pass/fail criterion (a non-degenerate-at-100 m control and the original 30 m configuration).

## Exact command lines
Whole evaluation (the only thing to run): `bash data/results/phase4/heldout/run_tunnel_heldout.sh` from the workspace root. Per run it executes
```
HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout/freeze/manifest_tunnel.sha256 OVERLAYS="install install_vio5 install_ll6" ROS_DOMAIN_ID=93 \
ZONES=<building.json of the world> src/storeyloc_localization/scripts/run_fusion_variant.sh <recording> <map.pcd> <out_dir> <registration> <imu|vio> <remap 0|1> <range>
  t02: data/sim/long_tunnel/t02 data/maps/long_tunnel_survey/map.pcd data/results/phase4/heldout/tunnel/t02/<cfg>_rep<k>   (cfg: L1 NDT_OMP imu 0 100 | L2 SMALL_GICP imu 0 100 | F1 SMALL_GICP vio 0 100 | F2 SMALL_GICP vio 1 100)
  c02: data/sim/long_corridor/c02 data/maps/long_corridor_survey/map.pcd data/results/phase4/heldout/tunnel/c02/<cfg>_r<30|100>   (cfg: L1, L2, F2 as above)
```
followed by `score_fusion.py` (t02: `--stretch 50`, c02: `--stretch 20`) and `aggregate_repeats.py <t02 scores> --check F2 --against L1 L2 --metric ate_all`. The
runner itself refuses a held-out recording unless HELDOUT_RUN=1 and a FREEZE_MANIFEST that verifies (`sha256sum -c`) are given.
Outputs: `data/results/phase4/heldout/tunnel/{t02,c02}/...`, `t02_r100_{table.md,scores.json,alongx.png,repeats.md}`, `c02_r{30,100}_*`.
Runs that already have a results.json are skipped (resume); results are never overwritten. Any change to a manifest file after sign-off voids the freeze.

## Dev variance (dev data, t01 and c01, repeated one run at a time on domain 93)
t01, range 100 (3 runs each; rep1 is the original T6b run):

| config | runs | ATE all [m] mean (min - max) | ATE stretch [m] mean (min - max) | max err [m] mean (min - max) | lost fraction mean (min - max) | strict lost fraction mean (min - max) | longest gap [s] mean (min - max) | coverage mean (min - max) |
|---|---|---|---|---|---|---|---|---|
| F2 | 3 | 0.254 (0.232 - 0.270) | 0.293 (0.259 - 0.310) | 0.478 (0.441 - 0.512) | 0.012 (0.000 - 0.036) | 0.126 (0.084 - 0.164) | 0.300 (0.300 - 0.300) | 0.885 (0.870 - 0.916) |
| L1 | 3 | 124.804 (124.804 - 124.804) | 92.451 (92.451 - 92.451) | 241.996 (241.996 - 241.996) | 0.779 (0.779 - 0.779) | 0.779 (0.779 - 0.779) | 0.500 (0.500 - 0.500) | 0.999 (0.999 - 0.999) |

c01, range 100, F2 (3 runs):

| config | runs | ATE all [m] mean (min - max) | ATE stretch [m] mean (min - max) | max err [m] mean (min - max) | lost fraction mean (min - max) | strict lost fraction mean (min - max) | longest gap [s] mean (min - max) | coverage mean (min - max) |
|---|---|---|---|---|---|---|---|---|
| F2 | 3 | 0.018 (0.017 - 0.019) | 0.029 (0.026 - 0.030) | 0.073 (0.070 - 0.078) | 0.000 (0.000 - 0.000) | 0.031 (0.000 - 0.073) | 0.333 (0.300 - 0.400) | 0.977 (0.939 - 1.000) |

Reading: L1 (NDT + IMU) gave the identical result on all three t01 runs (deterministic, no dropped scans: coverage 0.999). F2 is stable in ATE
(0.232 - 0.270 m on t01) but its scan coverage varies with load (0.87 - 0.92), which is the dropped-scan effect of the VIO TF lookup; the strict lost
fraction (13% on average on t01) counts those dropped scans, the bridged lost fraction does not. Nothing is tuned on these repeats.

## Planner sign-off (2026-11-26, before any held-out run)
Reviewed and accepted. Manifest verified (`sha256sum -c`: 40/40 OK), manifest sha256 057fd678...6c81a.
One condition added to the done-check BEFORE the run (it only makes the check stricter for F2): because ATE is computed
over published poses only, a LiDAR-only config that stops publishing could show a low ATE over a short covered part.
So F2 passes only if (1) its mean ATE over the 3 t02 runs is lower than the best LiDAR-only mean ATE (as above) AND
(2) its mean strict lost fraction is not higher than that LiDAR-only config's mean strict lost fraction. Coverage and the
longest gap are reported for every config. Re-runs only for an infrastructure failure (process crash, no data recorded),
documented with the reason; never because of a result.
