# Phase 2 results: localization inside a saved StrataSLAM map (2026-11-24)

**Goal:** a robot localizes inside a map that StrataSLAM saved earlier (StrataSLAM itself can only build maps). One floor; lidar_localization_ros2 does the localizing.
**Done when:** the error on a run *separate from the mapping run* is under 10 cm (the project plan's target), measured against ground truth, with the featureless corridor reported separately.

**Result: met.** With the realistic pipeline (StrataSLAM map, SMALL_GICP), the error is **1.7 cm RMS overall and 1.4 cm in the featureless corridor** (max 4.2 cm), with no position lost.

All numbers come from real runs on the dev machine and were independently recomputed by a separate checker with evo. Two runs repeated on a quiet machine reproduced their ATE and time of max error to the digit, so the runs are deterministic.

## Setup
| | |
|---|---|
| Mapping run | **s05**: floor 0. Starts at the east end, goes west at 1.2 m/s, visits rooms N0 → S0 → S1 and turns 270° in each, then returns east through the whole featureless corridor. 270 s |
| Test run | **s01**: recorded separately. Starts at the west end, goes east at 2.2 m/s, visits rooms in a different order (S1 → N0 → S0). Localized from settle end + 2 s (sim 77.2 s) to the end: 1309 scans |
| Map A, realistic | StrataSLAM (LiDAR + IMU + barometer) map of s05, built from a trimmed bag with ground truth removed. Floor 0 exported with `export_floor_pcd`. Placed in the building frame with an SE3 fit to the **mapping run's** ground truth (keyframe residual 2.6 cm); this acts like a survey that registers a map to a building |
| Map B, upper bound | "Oracle" map: s05 scans placed with ground-truth poses. Map error is zero, so this isolates localizer error |
| Localizer | lidar_localization_ros2 (upstream, unmodified). Config `src/storeyloc_localization/config/lidar_localization_sim.yaml`: 0.25 m scan voxel, NDT resolution 1.0 m, score threshold 1.5. **Nothing was tuned on s01** |
| Isolation from ground truth | Bag playback is an explicit allow-list: `/clock /lidar/points /imu`. `/rig/odom` (ground truth) never reaches the localizer. Ground truth sets only the initial pose at the start (plus the offset tests below) and is used for scoring |
| Scoring | Absolute ATE, with no alignment (map frame = building frame), matched by scan sim time within 0.02 s; SE3-aligned ATE also reported. The featureless corridor is the `building.json` polygon x 3..19 m, \|y\| < 1.4 m (316 of 1309 poses) |

## Map quality (s05, StrataSLAM)
| | |
|---|---|
| Floors / keyframes / loop closures | 1 / 406 / 38 |
| Keyframe ATE vs ground truth (SE3-aligned) | 2.6 cm RMS, 7.1 cm max; RPE at 1 m 1.6 cm |
| Map points vs oracle map, nearest neighbour | median 4.7 cm, p99 18 cm, 0.7 % > 20 cm |
| ... featureless corridor / rest | median 4.2 / 4.9 cm; p99 27 / 17 cm |
| Floor flatness | floor-plane tilt < 0.2°, offset < 3 cm; the exact value depends on outlier handling (0.07° / 7 mm with a \|z\| < 0.15 m floor selection). 1.4 % of points are scattered noise above or below the floor and ceiling, not a tilt |
| Offline time / RAM | 18.9 s / 135 MB for 192 s of data |

## Main result: s01 localized in maps built from s05
ATE is absolute (no alignment). Rate 1.0, every run 1309 / 1309 poses, 0 rejected scans, 0 lost episodes (error > 0.5 m).

| Map | Registration | IMU | ATE RMS / max | Featureless corridor | Rest | RPE 1 m | Yaw RMS | Align time median | CPU (% of one core) |
|---|---|---|---|---|---|---|---|---|---|
| A StrataSLAM | NDT_OMP | off | 4.6 / 10.1 cm | 5.2 cm | 4.3 cm | 2.4 cm | 0.18° | 3 ms | 42 |
| A StrataSLAM | NDT_OMP | on | 4.5 / 10.0 cm | 5.1 cm | 4.3 cm | 2.5 cm | 0.08° | 2 ms | 32 |
| A StrataSLAM | SMALL_GICP | off | 1.7 / 4.3 cm | 1.5 cm | 1.8 cm | 1.1 cm | 0.05° | 15 ms | 137 |
| **A StrataSLAM** | **SMALL_GICP** | **on** | **1.7 / 4.2 cm** | **1.4 cm** | **1.7 cm** | 1.0 cm | 0.05° | 15 ms | 109 |
| A via map server (`/map`) | SMALL_GICP | on | 1.9 / 5.0 cm | 1.3 cm | 2.1 cm | 1.0 cm | 0.05° | **2 ms** | **34** |
| B oracle | NDT_OMP | off | 2.8 / 18.3 cm | 2.1 cm | 3.0 cm | 3.2 cm | 0.15° | 3 ms | 38 |
| B oracle | NDT_OMP | on | 2.6 / 5.6 cm | 2.0 cm | 2.8 cm | 1.6 cm | 0.07° | 2 ms | 32 |
| B oracle | SMALL_GICP | off | 0.3 / 1.1 cm | 0.4 cm | 0.3 cm | 0.3 cm | 0.01° | 15 ms | 149 |
| B oracle | SMALL_GICP | on | 0.3 / 1.0 cm | 0.4 cm | 0.3 cm | 0.3 cm | 0.01° | 14 ms | 114 |

![ATE by zone](phase2/ate_by_zone.png)
![Error over time, best run per map](phase2/error_vs_time_best.png)

Per-run `results.json`, top-down trajectory and error-over-time plots are in `phase2/runs/<run>/`; the full tables are in `phase2/aggregate.md`.

## Findings
1. **Target met with a wide margin**, in every configuration, overall and in the featureless corridor. The worst run (NDT on the StrataSLAM map) is 4.6 cm RMS, 10.1 cm max.
2. **Map error and localizer error are separated.** On the oracle map, GICP's error is 0.3 cm, which is the localizer alone. On the StrataSLAM map it is 1.7 cm, so roughly 1.4 cm (a plain difference of RMS values) comes from the map: StrataSLAM's drift plus the 2.6 cm registration residual. The clearest example is a stable ~4 cm plateau from about 109.5 to 117.5 s (~7 cm with NDT). The robot is standing still inside room N0 (x = -8.4, y = 3.0) there; on the oracle map the error stays at 0.2–0.5 cm over the same stretch, and on Map A it drops back to 0.6–0.7 cm as soon as the robot leaves. So StrataSLAM's map is locally ~4 cm off in that room.
3. **SMALL_GICP is 2.5–9× more accurate than NDT_OMP.** NDT's 1 m cells put a floor of ~2.5 cm under it even on a perfect map. GICP costs more when the map comes from a PCD file (15 ms vs 3 ms per scan), but both keep up in real time.
4. **The map-server path is the cheapest way to run GICP: 2 ms per scan and 34 % CPU, against 15 ms and 109 % for the same map from a PCD file, at similar accuracy (1.9 vs 1.7 cm RMS; max 5.0 vs 4.2 cm).** The cause is upstream behaviour (lidar_localization_ros2, verified in its source):
   - with a PCD file and GICP, the node crops and re-voxelizes the target map *on every scan* (`local_map_update_distance` 0), and small_gicp rebuilds its KD-tree inside the timed alignment;
   - a map received on `/map` is voxelized and installed once.
5. **The featureless corridor is not hard in this simulation.** Its error matches or beats the rest of the floor, apart from NDT on Map A (5.2 vs 4.3 cm). Reasons: the 32-beam LiDAR always sees the corridor's end walls and the doorways within its 20 m range, and the long walls pin the lateral error. A real degeneracy test needs a longer corridor or a shorter-range sensor (planned with the degeneracy-aware fusion work).
6. **IMU preintegration barely changes ATE** with this smooth motion. It lowers yaw error, and it removes NDT's one large excursion on the oracle map (18.3 → 5.6 cm max). That excursion reproduced exactly on a re-run, so it is a real NDT effect, not noise.
7. **The score threshold (1.5, an untuned placeholder; not tuned on s01) does not need tuning here.** Healthy tracking never exceeds a fitness score of 0.04; the threshold of 1.5 sits ~40× above that, and only the wrong-initial-pose transients cross it.

## Robustness: wrong initial pose
SMALL_GICP + IMU; offset added to the ground-truth start pose (verified in the run logs).

| Map | Offset (x, y, yaw) | Recovered | Error < 10 cm and stays there after | Max error during recovery | ATE after recovery | Scans rejected |
|---|---|---|---|---|---|---|
| A | +0.5 m, -0.3 m, +10° | yes | first pose | — | 1.7 cm | 0 |
| A | +1.0 m, +1.0 m, +25° | yes | 2.3 s | 41 cm | 1.7 cm | 34 (2.6 %) |
| B | +0.5 m, -0.3 m, +10° | yes | first pose | — | 0.3 cm | 0 |
| B | +1.0 m, +1.0 m, +25° | yes | 0.1 s after first accepted pose | 38 cm | 0.3 cm | 13 (1.0 %) |

How the small offset is absorbed: upstream lidar_localization_ros2 refines the initial pose with an NDT initializer over the first 5 scans before switching to GICP, so the first published pose is already corrected. With the large offset, the first scans are rejected (`bad_match`) until it has converged. Global relocalization from an unknown pose is a later phase.

## Also built in Phase 2
| Package / file | Purpose |
|---|---|
| `src/storeyloc_map_server` (C++) | Loads a saved StrataSLAM v1 map and serves one floor on `/map` (transient-local). Floor switching via `/map/select_floor`; frames `fused | placement | floor_local`; z-crop; `/map/floor_info`, `/map/keyframes`; CLI `export_floor_pcd`; 9 gtests on a synthetic fixture |
| `src/storeyloc_localization` | Localizer config; `localize_bag.launch.py` (ground-truth-free playback); oracle-map builder; `register_map.py`, `compare_maps.py`; scorer `eval_localization.py`; `aggregate_phase2.py`; `scripts/phase2/run_phase2.sh` (reproduces every run above); RViz live view `view_localization.sh` |
| Driver soft start (`storeyloc_sim_driver`) | The rig now starts from its real pose, holds it for 1 s, then moves to the scenario start at ≤ 0.5 m/s. The start-up IMU spike is gone: max \|a\| over the whole bag is 11–20 m/s², previously 2,314 m/s² |
| `scripts/validate_recording.py` | Additionally fails on an IMU spike anywhere in the bag, on a recorder that did not exit cleanly, and on a recording more than 3 s shorter than its scenario |
| `scripts/env_localhost.sh`, `config/dds/` | ROS 2 (CycloneDDS) and Gazebo traffic restricted to loopback |
| Recordings | s01–s05 re-recorded (15 GB, all pass the strict validator). s05 is new |

## Problems found and fixed
1. **A recording froze when the Wi-Fi reconnected**, even with localhost-only discovery. The kernel log shows `wlo1: associated` in the same second the bag stopped growing. CycloneDDS was still announcing and sending to the Wi-Fi address. Fix: a CycloneDDS config bound to `lo` with multicast off. Checked: no ROS socket is bound to the Wi-Fi address. *Not yet proven against a real Wi-Fi reconnect* (none happened afterwards); some wildcard (0.0.0.0) receive sockets remain, which are not affected by an address change.
2. **The validator passed that truncated recording** (230 of 308 s), because it never checked completion. Fixed (see above). It was shown to fail on the truncated bag before that bag was deleted.
3. **StrataSLAM's floor 1 in the old 3-floor map sits ~0.6 m too high**, found while testing the map server: mean keyframe height 4.09 m vs 3.5 m; the fused floor transform has z = 3.94. This floor was entered by the stairs that Phase 1 found misclassified, but there the climb was measured too *small* (2.99 m), so the link is unclear. Not investigated. It does not affect Phase 2 (floor 0 only) and remains open for Phase 3.

## Limitations
- One test run in one simulated building; the simulated LiDAR has no motion distortion and ideal geometry. Real-data numbers will be worse.
- One floor. Floor switching on `/map` works (checker-verified) but is not yet driven by a floor estimate; that is Phase 3.
- The StrataSLAM map's placement in the building frame uses the mapping run's ground truth (a stand-in for a survey). Using only the first keyframe instead changes the registration by 5 cm.
- Recording real-time factor dropped from 1.00 to ~0.94 with the new setup, probably from other jobs running at the same time. Consumers use sim time, so the data is unaffected.

## Reproduce
```bash
source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
# 1) record + validate (s01 = test run, s05 = mapping run)
for s in s01_floor_loop s05_floor0_mapping; do n=${s%%_*}
  ROS_DOMAIN_ID=84 GZ_PARTITION=rec scripts/record_scenario.sh three_floor_identical \
    src/storeyloc_sim_driver/scenarios/$s.yaml data/sim/three_floor_identical/$n
  python3 scripts/validate_recording.py data/sim/three_floor_identical/$n; done
# 2) StrataSLAM map of s05 (start = settle end + 2 s = 78 s; ground truth stripped)
python3 docs/results/phase1_strataslam/scripts/trim_bag.py data/sim/three_floor_identical/s05/bag data/sim/three_floor_identical/s05_trimmed/bag 78.0
ros2 launch strataslam_ros strataslam.launch.py profile:=$PWD/config/strataslam/gazebo_lidar_imu_baro_s05.yaml \
  bag:=$PWD/data/sim/three_floor_identical/s05_trimmed/bag viewer:=false
strataslam fuse data/maps/s05_lidar_imu_baro
# 3) floor-0 clouds, registration, oracle map, map comparison
S=src/storeyloc_localization/scripts
install/storeyloc_map_server/lib/storeyloc_map_server/export_floor_pcd data/maps/s05_lidar_imu_baro 0 data/maps/s05_strataslam_floor0.pcd --frame fused --voxel 0.1
python3 $S/register_map.py --keyframes data/maps/s05_lidar_imu_baro/floor_000/keyframes.csv --gt data/sim/three_floor_identical/s05/groundtruth.tum \
  --out_prefix data/maps/s05_lidar_imu_baro_T_world_map --pcd_in data/maps/s05_strataslam_floor0.pcd --pcd_out data/maps/s05_strataslam_floor0_world.pcd
python3 $S/build_oracle_map.py data/sim/three_floor_identical/s05 0 data/maps/s05_oracle_floor0.pcd --voxel 0.1 --t0 78
python3 $S/compare_maps.py data/maps/s05_strataslam_floor0_world.pcd data/maps/s05_oracle_floor0.pcd
# 4) all localization runs (~50 min), then tables and plots
$S/phase2/run_phase2.sh
.venv-eval/bin/python $S/aggregate_phase2.py data/results/phase2 --plots_dir docs/results/phase2 --copy_runs docs/results/phase2/runs \
  --gt data/sim/three_floor_identical/s01/groundtruth.tum > docs/results/phase2/aggregate.md
# watch one live in RViz (run the scripts from src/, as here, not from install/)
ROS_DOMAIN_ID=42 $S/view_localization.sh data/sim/three_floor_identical/s01 data/maps/s05_strataslam_floor0_world.pcd true SMALL_GICP
```
