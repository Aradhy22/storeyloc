# Phase 1 results: multi-floor simulation + StrataSLAM baseline (2026-11-24)

All numbers come from real runs on the dev machine (Ubuntu 24.04, ROS 2 Jazzy, RTX 4050 Laptop 6 GB, 16 cores) and were independently recomputed by a separate checker. Raw recordings (~11 GB) live in `data/` and are not committed; everything needed to regenerate them is.

## Simulator choice
| Option | Verdict |
|---|---|
| **Gazebo Harmonic** (gz sim 8.15) | **Chosen.** GPU LiDAR, RGB-D, IMU and an air-pressure sensor with a ROS bridge to `sensor_msgs/FluidPressure` |
| Isaac Sim | Not viable: documented minimum is a 16 GB RTX 4080-class GPU (this machine: 6 GB) |
| Webots | No barometer sensor |
| StrataSLAM's built-in sim | Kept as a fast companion: deterministic and exact, but one fixed building, feature-level camera (grey images), no LiDAR intensity |

Feasibility spike (`phase1_gazebo_spike/`): all sensors at nominal rate, RTF 1.00 with every sensor on, ~130 MB GPU, ~75 % of one core. Barometer over a 3.503 m elevator ride gave **3.496 m** (−7 mm); pressure noise ≈1 Pa vs ≈42 Pa per floor.

## What was built
| Package / file | Purpose |
|---|---|
| `src/storeyloc_sim` | Parametric N-floor building generator (Python → SDF): rooms, real stairs, elevator on a prismatic joint, featureless corridor, procedural textures, LiDAR retro values; `building.json` ground truth for floors, stair zones and the elevator. Worlds `three_floor_identical` and `three_floor_distinct`. Deterministic: regenerating is byte-identical |
| Sensor rig | Gantry-driven (x, y, z, yaw joints) so scripted trajectories, including stairs, give a physically consistent IMU and exact ground truth |
| `src/storeyloc_sim_driver` (C++) | Scenario driver: walk/turn/stairs/elevator segments → minimum-jerk trajectory at 250 Hz on sim time; ground-truth + floor-label recorder; 8 unit tests |
| `src/storeyloc_viz` (C++) | odom→TF, path, floor label; RViz config; live and replay launch files |
| `scripts/record_scenario.sh` | One-command recording: process-group cleanup with trap, stale-process refusal, localhost-only networking, watchdog |
| `scripts/validate_recording.py` | Strict validator: fails on rate deviation >5 %, timestamp disorder (GT, /clock, /imu, /lidar), GT/clock span mismatch, floor-plateau error >5 cm, IMU spikes after settle. Each failure path was proven on fabricated cases |

## Recorded scenarios (world `three_floor_identical`)
| | s01 floor loop | s02 stairs up | s03 elevator 0→2→0 | s04 3-floor tour |
|---|---|---|---|---|
| Sim duration | 138.8 s | 151.8 s | 162.6 s | 286.2 s |
| LiDAR / RGB-D / IMU / baro / GT | 10.00 / 15.16 / 200.0 / 20.0 / 50.0 Hz | same | same | same |
| Floor transitions | — | 0→1 @ 73.7 s | 0→2 @ 48.1 s, 2→0 @ 107.6 s | 0→1 @ 109.1 s (stairs), 1→2 @ 191.8 s, 2→0 @ 260.4 s (elevator) |
| GT plateau error | 1.0 mm | 3.4 mm | 7.2 mm | 4.7 mm |
| Barometer plateau vs GT | — | — | — | 1.6 / 1.8 / 2.0 cm (floors 0/1/2) |
| IMU spikes after settle | 0 | 0 | 0 | 0 |
| RTF while recording | 1.00 | 1.00 | 1.00 | 1.00 |

Known issue: every bag has an IMU spike burst (up to 2,314 m/s²) at t≈4.5 s during the driver's start-up "settle" fly-in, before the scenario begins. Consumers must start after the settle segment (marked in `floors.csv`). Fix planned: driver soft-start from the current pose.

## Baseline: StrataSLAM (mapping mode) on s04
Details, commands, plots: `phase1_strataslam/README.md`. Input started at t = 10 s; ground-truth odometry removed from the bag; camera extrinsic converted to the optical frame.

| | LiDAR + IMU + baro | + RGB-D camera |
|---|---|---|
| **ATE RMSE, fused** (SE3, no scale) | **0.312 m** | **0.314 m** |
| ATE RMSE, per-floor placements before fusion | 0.583 m | 1.216 m |
| RPE RMSE (1 m), fused | 0.092 m | 0.102 m |
| Floors created | 3 (correct) | 3 (correct) |
| Returned to floor 0 recognised as floor 0 | yes | yes |
| Keyframes on correct floor | 99.6 % (100 % outside transitions) | 99.6 % (100 %) |
| Transitions detected | 3/3, all typed **elevator** | same |
| Offline wall time / peak RAM | 20.6 s / 136 MB | 48.0 s / 681 MB |

Findings:
- Identical floors were kept separate, and the return to floor 0 was recognised.
- **Stairs fail:** classified as elevator, height gain 2.99 m vs 3.5 m true. This is the dominant error source; cause not yet investigated (hypothesis: LiDAR odometry under-tracks z in the narrow stairwell).
- Elevator heights are accurate: 3.43 m vs 3.5, −6.99 m vs −7.0.
- The camera did not improve accuracy in this single run and cost 2.3× time and 5× memory.
- StrataSLAM is mapping-only: it cannot localize against this saved map, which is the gap Phase 2 starts to close.

## Problems found and fixed during Phase 1
1. Leftover Gazebo servers overlapped later recordings (sensor rates ×4) → process-group shutdown + refusal to start + strict validator.
2. A Wi-Fi network change mid-recording broke DDS → localhost-only ROS 2 / Gazebo traffic + bag-growth watchdog.
3. Building-JSON key mismatch between generator and driver → fixed, plus a test against a real generated file.
4. Barometer offset in a plot was a reference-window mistake in the analysis, not the data → fixed.

## Reproduce
```bash
source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
ROS_DOMAIN_ID=84 GZ_PARTITION=rec scripts/record_scenario.sh three_floor_identical \
  src/storeyloc_sim_driver/scenarios/s04_multi_floor_tour.yaml data/sim/three_floor_identical/s04
python3 scripts/validate_recording.py data/sim/three_floor_identical/s04
ros2 launch storeyloc_viz replay.launch.py bag:=data/sim/three_floor_identical/s04/bag rate:=2.0
# StrataSLAM baseline: see docs/results/phase1_strataslam/README.md
```
