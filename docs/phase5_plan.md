# Phase 5 plan: Benchmark v1 (simulation benchmark + Elevator-LIO real-data pilot)

Started 2026-11-30. Planner document: goal, done-check, findings that changed the plan, tasks.

## Why the plan changed (dataset check, 2026-11-30)

`docs/PROJECT_PLAN.md` section 5.2 planned two real datasets. A check of their pages found:

| | Elevator-LIO (HF `xiaofan0100/Elevator-LIO-Dataset`) | NUFR-M3F (Kaveti et al., CASE 2023) |
|---|---|---|
| Barometer | none listed | none listed |
| Camera | `/camera/image/compressed` only in Mall2 and Office3; no depth | 7 global-shutter cameras; ZED stereo only in the Snell building |
| LiDAR | Livox MID-360, `livox_ros_driver2/CustomMsg` (not PointCloud2) | 128-channel lidar |
| IMU | `/livox/imu` (built into the MID-360) | MEMS IMU |
| Ground truth | no GT files; some bags have `/LIO/set_elevator_flag` | not stated on the page |
| Format / size | ROS 1 bags, 20 sequences, 18.9 GB, direct HF download | Google Drive, ~1.09 TB (full runs 515 + 573.5 GB) |
| Sequences | Campus 1-4, Dormitory 1-4, Mall 1-2, Office 1-10 (building pairing not stated) | per building one full run, cut into floor/transit segments (not repeat runs) |
| License | CC BY 4.0 | not stated |

From the Elevator-LIO paper (arXiv 2605.24495, Table III) and README: the reference available for the real sequences is
(a) the number of elevator segments per sequence (79 in total; e.g. Office1-10: 2-3 each, Dormitory4: 13) and (b) the
terminal vertical error e_z = z_end - z_ref against the floor height (z_ref = 0 for return-to-origin sequences); "complete
trajectory-level ground truth is unavailable". Several sequences reach the same floor by elevator and by stairs. The IMU runs
at about 200 Hz (units not stated: check in T1). `/LIO/set_elevator_flag` is an operator trigger (std_msgs/Bool) used where
their automatic detection failed. Building pairing between sequences is not stated; Office includes handheld and
vehicle-mounted runs. Their method reaches |e_z| < 1 cm on 17 of 20 sequences (their own LIO, not localization in a map).

Consequences: StoreyLoc's floor estimator needs a barometer that neither dataset has; NUFR-M3F does not fit on this machine
(106 GB free) and has no stated license; Elevator-LIO has no ground-truth trajectories. The owner chose (2026-11-30):
**simulation benchmark + Elevator-LIO pilot**.

## Goal

A first benchmark report `docs/results/phase5.md` that (1) measures StoreyLoc against its baselines and ablations on the
simulation data with a full metric suite, including a new **no-barometer** mode, and (2) runs StoreyLoc on real data
(Elevator-LIO) for the first time, scored only on what that data supports.

## Done-check

1. `docs/results/phase5.md` exists with the results tables and plots; every number traces to a run directory and a script.
2. Simulation: one table over the same recordings for StoreyLoc (full), lidar_hyp, legacy (Phase 3), B0 (threshold floor),
   B1 (no zone gate), and the ablations −camera, −VIO, −barometer; metrics: ATE/RPE, floor accuracy (strict/tolerant),
   transition detection precision/recall/F1, time to correct floor after each ride, relocalization success / time / false
   accepts on the kidnap sets, latency per scan and CPU/RAM.
3. No-barometer floor mode implemented in `storeyloc_floor_belief` behind a parameter (default unchanged), with unit tests,
   and evaluated on the simulation runs (its cost vs the barometer mode is reported).
4. Elevator-LIO: sequences converted (ROS 1 → ROS 2, Livox CustomMsg → PointCloud2, IMU units checked); a map built from one
   sequence; StoreyLoc run on at least two other sequences of the same building; reported: elevator rides detected vs the
   rides in the data (and `/LIO/set_elevator_flag` where present), floor changes, vertical consistency when the run returns
   to a floor, plus every caveat (no ground truth, building pairing inferred).
5. `scripts/test.sh` passes; the default pipeline's simulation results are unchanged (regression check on s09 / s13).
6. Results are labelled honestly: comparisons on development data are comparisons, not held-out claims.

## Tasks

| # | Task | Check |
|---|---|---|
| T1 | Elevator-LIO intake: download, inspect topics/rates/units per bag, convert to ROS 2 mcap with PointCloud2, find which sequences share a building (paper + quick LiDAR odometry overlap) | per-bag inventory table; converted bags play in RViz; IMU gravity ≈ 9.81 m/s² after unit fix |
| T2 | No-barometer floor mode (vertical from the localizer z + IMU, ride detection without pressure), unit tests | tests pass; s09 / s13 evaluated with `use_baro:=false` |
| T3 | Metric suite: transition F1, time to correct floor, RPE (evo), latency / CPU / RAM during replays | scripts produce the numbers on s09 |
| T4 | Simulation baseline + ablation matrix (s09, s13, kidnap sets s10-s12, tunnel t02) | one table, run dirs listed |
| T5 | Elevator-LIO mapping (StrataSLAM, LiDAR + IMU, no barometer) and StoreyLoc localization runs | maps + localization outputs; elevator / floor metrics |
| T6 | Report, plots, README update | done-check 1-6 |

## T1 findings (2026-11-30)

- All 20 bags downloaded (18 GB, `data/real/elevator_lio/`). Inventory: `data/results/phase5/elio_inventory.json`
  (script `src/storeyloc_localization/scripts/real/elio_inventory.py`).
- **IMU acceleration is in g** (|a| = 0.991-1.006 over the first 2 s of every bag) at 200 Hz: the converter multiplies by
  9.80665 (Office1 after conversion: |a| = 9.78 m/s^2).
- **Two LiDAR configurations**: 50 Hz x 4000 points (Campus1-4, Dormitory1-4, Mall2, Office1, Office3, Office4) and
  10 Hz x 20000 points (Mall1, Office2, Office5-10). The converter merges into 10 Hz scans on a fixed 0.1 s grid
  (Office1: 942 scans for 94.1 s).
- Durations 94-706 s. Camera only in Mall2 and Office3. Operator elevator trigger `/LIO/set_elevator_flag` in Campus1,
  Campus3, Campus4 and Mall1.
- The sensor is **tilted** (Office1 gravity in the IMU frame (0.17, -3.84, 8.99) m/s^2, about 23 deg): any vertical signal must
  be taken in the world frame, not along the sensor z axis.
- Converter: `src/storeyloc_localization/scripts/real/elio_convert.py` -> `data/real/elevator_lio_ros2/<seq>/` (mcap):
  `/lidar/points` (PointCloud2 x, y, z, intensity, t), `/imu`, `/clock` (100 Hz), `/tf_static` (lidar_link from
  `calibration_offsets.yaml`), `/camera/image/compressed`, `/reference/elevator_flag`.

## T2 approach (no-barometer floor mode), to be prototyped offline first

The floor estimator (`storeyloc_floor_belief`) is built around the barometer: pressure drives the height Kalman filter, ride
detection (0.5 m in 6 s, or the elevator fast path |vz| > 0.25 m/s) and the drift anchoring. Without a barometer:
1. **Elevator rides from the IMU alone**: attitude from a complementary filter (the sensor is tilted and, handheld, moves),
   world-frame vertical acceleration, a ride = acceleration pulse ... deceleration pulse while the robot is nearly still;
   vertical velocity integrated between the two rest states with zero-velocity updates at both ends (bias from the rest
   before the ride); ride height = integral; floor change = round(height / floor spacing).
2. **Stairs**: localizer z where scans are available, otherwise the same bounded IMU integration over the flight.
3. The zone gate stays: a change is still only possible inside a mapped stairwell or elevator zone.
Prototype as a Python tool on (a) the simulation recordings (ground truth available: ride count, height per ride) and (b)
Elevator-LIO (ride counts per sequence from the paper's Table III; return-to-start sequences give a zero-sum check). Only
then port to the C++ node behind `use_barometer:=false`.

## T2 prototype v1 results (2026-11-30, `scripts/real/imu_ride_detect.py`, `data/results/phase5/rides_eval_v1.json`)

IMU-only elevator ride detection and height (complementary-filter attitude, world-frame vertical acceleration, pulse pairing,
zero-velocity-bounded double integration; stairs are not handled by this detector):
- Simulation (truth from floors.csv): all elevator floor changes correct (height / 3.5 m rounded) in 7 of 9 runs
  (s03, s07, s08, s09, s10, s11, s13); s09 heights +3.53 / +3.53 / -6.59 m vs +3.5 / +3.5 / -7.0 m. Wrong: s04 (stairs right
  before the elevator: wrong pulse pairing, +7.99 / -1.99 vs +3.5 / -7.0) and s12 (a false 1.02 m "ride" during stairs).
- Elevator-LIO (paper Table III segment counts): 72 detected of 79; exact count in 14 of 20 sequences; 0 detected in
  Office3, Office4, Office5 (to investigate); per-floor heights ~3.7-3.9 m in the office building; Dormitory4: 11 rides of
  ~5.9 m and one -63 m descent (paper: 138.9 m of vertical travel). Net height over the run: Office1 +0.29, Office2 +0.22,
  Office6 +0.36, Mall1 +0.28, Dormitory4 +1.53 m (consistent with a return to the start floor, which the data does not state);
  large unexplained net heights in Dormitory1-3, Campus1, Campus3, Mall2.
Next: fix the pairing next to stairs (s04), reject stairs/walking pulses (s12), investigate Office3-5, then port to C++.

## T2 prototype v4 (2026-11-30): fixes and where tuning stops

Changes after v1: closest start pulse + impulse symmetry (the speed gained must be lost: |impulse| ratio 0.4-2.5), pulse edges
by hysteresis relative to the pulse peak (35 %, >= 0.05 m/s^2, grown at most 3 s), the platform calm (gyro < 0.35 rad/s) for
>= 70 % of the ride, minimum ride height 1.5 m (the sim rig's ~1 m settle at the start is not a floor change).
- Simulation: all elevator floor changes correct in **9 of 9** runs (s03, s04, s07-s13); e.g. s04 +3.56 / -7.06 m vs
  +3.5 / -7.0 m (v1 failed s04 and s12).
- Elevator-LIO: 64 of 79 segments detected (exact count in 10 of 20). v1 found 72 but was wrong on two simulation runs.
  Office3-5 detect nothing: the platform moves hard for most of the run (median |gyro| 0.9-2.3 rad/s, |a| above g), which
  stalls the attitude correction; IMU-only floor tracking does not cover that case.
- **Tuning stops here.** Four versions were compared while looking at the Elevator-LIO counts, so those counts are now
  development data, not an independent test; the report will say so. Next: the C++ port behind `use_barometer:=false`.
Results: `data/results/phase5/rides_eval_v1.json` ... `rides_eval_v4.json`.

Note: the worker/checker agents run on a model whose weekly limit is exhausted until 2026-12-03; until then the planner does
the work and the checks, and the results get an independent checker pass once the agents are available again.
