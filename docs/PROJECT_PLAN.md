# StoreyLoc — Multi-floor LiDAR + Camera Localization with Learned Reliability

> Working name; rename freely. Plan date: 2026-11-24. Target stack: ROS 2 Jazzy, Ubuntu 24.04, Gazebo Harmonic.

## 0. Goal and definition of done

**Goal:** an open-source ROS 2 system that builds a multi-floor 3D map of a building with LiDAR + camera + IMU (+ barometer), and then **localizes a robot in that saved map across floors**, including through stairs, ramps and elevators, recovering automatically when lost. Reinforcement learning makes localization adapt to hard scenes (corridors, glass, crowds, elevator exits). All of it is benchmarked against existing systems in simulation and on public real datasets.

**Done when:**
1. One command (`docker compose up demo`) runs a Gazebo multi-floor building where the robot maps, saves, restarts in localization mode, rides an elevator and walks stairs, and stays localized. A live plot shows its floor belief.
2. A benchmark suite reports ATE/RPE, floor-ID accuracy, relocalization success/time and CPU load on sim and on at least 2 real public datasets, with baselines.
3. The RL policy is compared against fixed parameters and a hand-written rule-based adapter (ablation table), and the result is reported honestly either way.
4. Public repo with CI, docs, demo videos/GIFs, a project page and a technical report.

---

## 1. Analysis of the source projects (verified against their code)

### 1.1 lidar_localization_ros2 (rsasaki0109) — *the localization engine*
| | |
|---|---|
| What | Map-based 3D LiDAR localization for ROS 2 / Nav2, v1.12.0, BSD-2-Clause, Jazzy main target (Humble supported), actively maintained (last commit 2026-11-23), 99 test files, CI |
| How | Lifecycle node `PCLLocalization`; per-scan scan-to-map registration around a seed (last pose, odom/twist, or IMU preintegration). Backends: NDT, NDT_OMP, GICP, GICP_OMP, small_gicp GICP/VGICP. Fitness + inlier gate (`score_threshold` 2.0), odometry bridge during rejected scans, optional GTSAM smoother |
| Outputs | `pcl_pose`, `alignment_status` (diagnostics), `reinitialization_requested`, map→odom or map→base TF |
| Hooks we use | `map_switch` topic (String path → loads a new map), `reinitialization_requested`, single seed function `selectRegistrationSeed`, all tunables are ROS params |
| Gaps | **Single map, no floor concept** (map_switch swaps the whole map); **no camera** at all; CPU only; global relocalization lives in separate Python nodes (default BBS2D, BBS3D opt-in) and the README calls it not production-ready; C++ default `NDT` vs preset `NDT_OMP` mismatch; whole-map target by default; 150+ parameters to tune by hand |

### 1.2 Stereo-inertial-slam (ekrrems) — *visual-inertial ideas, not a dependency*
| | |
|---|---|
| What | From-scratch C++17 stereo visual SLAM + IMU fusion (Eigen/OpenCV/Ceres), MIT, **no ROS**, 4 commits (Nov 2026), ~7k LOC |
| How | ORB + grid bucketing, stereo row matching, local-map PnP-RANSAC tracking, Ceres local BA with chi² gating, proximity-based loop closure + SE(3) pose graph, SGBM dense map. IMU enters only through a **loosely coupled robocentric ESKF** fed by VO pose deltas |
| Strengths | Readable, self-contained; built-in evaluation (ATE/Umeyama, RPE, KITTI metrics); explicit IMU-gap covariance model |
| Gaps | KITTI-only loader with hard-coded calibration/IMU tuning; IMU not used in tracking, no preintegration; loop search is O(N) proximity, no BoW; no relocalization or map reload; no mapping thread; no tests; empty placeholder files (Atlas/System) |
| Verdict | Too young to depend on. Use it for: (a) the **ESKF design** as a lightweight VIO prior for the localizer, (b) its **evaluation code** as a starting point for the benchmark, (c) **stereo → depth** (SGBM) so stereo cameras can feed an RGB-D-style pipeline. Port the pieces to ROS 2 and credit it (MIT). |

### 1.3 StrataSLAM (EasyNavigation, URJC) — *the multi-floor mapper*
| | |
|---|---|
| What | Multi-floor 3D SLAM for ROS 2 Jazzy, v0.2.0, Apache-2.0, announced 2026-11-09, ~23k C++ LOC, ~319 GTests, CI + nightly benchmarks, 84 design records |
| How | Own odometry: LiDAR scan-to-map GICP (small_gicp), RGB-D ORB+PnP visual odometry, GTSAM IMU preintegration, barometer. **One iSAM2 graph per floor**; a three-layer "floor gate" forbids cross-floor loops so identical floors never merge. FloorManager detects transitions from odometry z, barometer and IMU, then classifies elevator / stairs / ramp / aerial (elevator = baro Δz ≥ 1 m with little odometry Δz, or IMU-integrated Δz ≥ 1 m while odometry is static; ramp vs stairs by median slope < 15°). Offline `strataslam fuse` stacks floors in a 4-DoF frame |
| Map format | Open, versioned (v1): manifest, per-floor keyframes, clouds (PCD), ORB descriptors, Scan Context descriptors, `transitions.yaml`, global cloud |
| Gaps | **Mapping only: no localization against a saved map** (launch accepts only `mode:=map`; the map reader is only used by the offline fuse tool). Relocalization only inside the current run. No Nav2 integration. The published results table covers only TUM xyz + one KITTI drive; real multi-floor runs (Summit XL on ramps, hand-held LiDAR + OAK-D on stairs, hand-held elevator rides) appear only as notes in the decision log / announcement, **with no published multi-floor accuracy numbers**. Visual path weakly tested on real data. Cross-floor alignment needs manual hints for identical floors |

### 1.4 What each brings to the merged system
```
StrataSLAM  ──► MAPPING MODE: per-floor maps + transition locations + descriptors
                         │  (map format v1 is the contract between the two modes)
                         ▼
lidar_localization_ros2 ──► LOCALIZATION MODE: per-floor scan-to-map tracking
Stereo-inertial-slam    ──► VIO prior (ESKF), stereo depth, evaluation code
NEW (this project)      ──► floor belief, cross-modal relocalization, RL adaptation,
                            multi-floor sim benchmark, Nav2 glue
```
Licenses (BSD-2, MIT, Apache-2.0) are compatible; release under **Apache-2.0** and keep upstream notices. Prefer depending on upstream via a `.repos` file and sending improvements upstream (e.g. a `mode:=localize` PR to StrataSLAM) over copying code.

---

## 2. Does this already exist? (state of the art and gaps)

| System | What it does | Why it is not this project |
|---|---|---|
| **StrataSLAM** (2026) | Multi-floor SLAM, stairs/elevators, ROS 2 | Mapping only; no saved-map localization; no published real multi-floor accuracy numbers |
| **S-Graphs 2.0** (2025) | Hierarchical semantic LiDAR SLAM, validated in multi-floor buildings | SLAM, not prior-map localization; LiDAR-only; heavy semantic pipeline |
| **Elevator-LIO** (2026) | LiDAR-inertial odometry that survives elevator rides | Odometry only, no prior map or floor ID; code availability not confirmed |
| **MUFE / MuNES** | Multi-floor map building incl. elevator / multi-floor path planning | Mapping/planning, ROS 1 era, no localization |
| **lidar_localization_ros2**, **FAST_LIO_LOCALIZATION2**, Lidar_nav2_ws (KISS-Matcher + small_gicp) | Prior-map LiDAR localization | Single map, LiDAR-only, no floors |
| **SuperLoc** (2024) | Prior-map LiDAR-inertial localization that predicts alignment risk (degeneracy) | Single floor, no camera; rule/model-based, not learned policy (good baseline) |
| **FAST-LIVO2 / R3LIVE / LVI-SAM** | Tightly coupled LiDAR-inertial-visual odometry & mapping | Odometry/mapping, not saved-map multi-floor localization; FAST-LIVO2 is compute-heavy; R3LIVE fails on stair sequences; LVI-SAM fails in 9 benchmark sequences |
| **DOA** (2025) | PPO agent for LiDAR SLAM degeneracy compensation | Single-sensor, single-floor, SLAM not localization |
| **PUL-SLAM, Isaac-Lab active SLAM** (2025–26) | DRL exploration with pose-uncertainty rewards | Exploration, not localization in a known multi-floor map |

**Conclusion:** no open-source system does *saved-map, multi-floor, LiDAR + camera localization with automatic floor switching through elevators/stairs*. Also missing in the open: (a) camera-based relocalization against a LiDAR-built map in ROS 2, (b) a multi-floor benchmark with trustworthy ground truth (existing datasets rely on floor checkpoints or LIO-SAM poses), and (c) learned localization adaptation evaluated against a strong rule-based baseline.

---

## 3. System architecture

```
                 ┌──────────────────────── MAPPING MODE ───────────────────────┐
 LiDAR, RGB-D/   │ StrataSLAM (+ our stereo→depth adapter, + our map extras)   │
 stereo, IMU,  ──►  per-floor graphs ─► saved map v1 (+ storeyloc.yaml extras: │
 barometer       │  transition zones as polygons, per-floor height/pressure)   │
                 └─────────────────────────────────────────────────────────────┘
                                         │ map dir
                 ┌────────────────────── LOCALIZATION MODE ────────────────────┐
                 │ storeyloc_map_server: loads all floors, descriptor DBs,     │
                 │   transition graph; serves current-floor submap             │
                 │ storeyloc_floor_belief: discrete Bayes/HMM over floors      │
                 │   (baro, IMU vertical accel, odom z, transition-zone prior) │
                 │ storeyloc_vio: ESKF (IMU + visual odometry) → seed/bridge   │
                 │ lidar_localization_ros2: scan-to-map on current floor       │
                 │ storeyloc_reloc: Scan Context + visual BoW/PnP → GICP check │
                 │ storeyloc_policy (RL): adapts weights/params/reloc trigger  │
                 │ → map→odom TF, pose+covariance, floor_id, diagnostics → Nav2│
                 └─────────────────────────────────────────────────────────────┘
```

### 3.1 New core ideas (the "discover/make new things" part)
1. **Map-constrained floor transitions.** StrataSLAM already records *where* transitions happened. Turn that into a **transition graph**: a floor change is only possible inside a mapped elevator or stair zone. The floor HMM's transition matrix depends on the robot's position, so a barometer drift or a person jumping on a ramp cannot flip the floor estimate in the middle of a corridor. This also tells you which identical floor you are on: you can only reach floor 4 from floor 3's elevator.
2. **Elevator-exit relocalization.** An elevator ride breaks LiDAR/visual odometry (the cabin moves; the scene doesn't). On door-open, the floor belief gives the target floor and the transition zone gives the pose prior (the elevator door on that floor). Relocalize with a tiny search instead of a global one. The same applies to stair landings.
3. **Cross-modal relocalization.** When LiDAR is ambiguous (long corridor, symmetric floors), match camera images to the map's stored ORB/BoW keyframe descriptors, solve PnP against map points, then verify with GICP. This fills the "camera → LiDAR map relocalization in ROS 2" gap.
4. **Degeneracy-aware fusion.** Compute the registration Hessian's eigenvalues per scan (observability, as in SuperLoc/DOA). In degenerate directions, lean on VIO/odometry instead of letting NDT slide down the corridor.
5. **Learned reliability (RL).** Section 4.

### 3.2 Merge plan, concretely
- **StrataSLAM additions:** `stereo_depth` adapter node (port SGBM from Stereo-inertial-slam) so stereo rigs work; a `storeyloc.yaml` sidecar written at save time (transition zones as polygons, floor heights, reference pressure); optionally upstream a `mode:=localize` that hands off to our stack.
- **lidar_localization_ros2 additions:** our map server drives `map_switch` per floor. Better: add a per-floor map cache so floor switches don't reload from disk. Feed the VIO seed through the odom/twist input. Expose registration Hessian eigenvalues in `alignment_status`. Keep changes small and PR-able.
- **Stereo-inertial-slam port:** take the robocentric ESKF and its IMU-gap model and turn it into a ROS 2 node with standard topics. Add IMU preintegration later if needed. Drop its KITTI loader.

---

## 4. Where reinforcement learning fits (and where it doesn't)

Be precise here; it's what reviewers poke at. Use RL only where the decision is sequential and has delayed consequences. Use supervised learning where labels exist.

### RL-A (core): adaptive localization policy
- **Observation (per scan, ~20 dims):** registration fitness, inlier ratio, Hessian eigenvalues (min/max/condition), iterations used, visual inlier count, IMU excitation, speed, floor-belief entropy, time since last relocalization, distance to nearest transition zone.
- **Action:** discrete or continuous. Covariance scales for LiDAR vs VIO, voxel leaf size, max range, NDT resolution or backend choice, and "trigger relocalization now".
- **Reward:** `−‖pose error‖ (from GT) − λ·compute_ms − big penalty on divergence/lost + bonus for fast recovery`.
- **Key trick: train on bag replay, not live sim.** The policy's actions change only the localizer, not the robot's motion. So every recorded bag with ground truth is a free RL environment: replay it, run the localizer with the policy's parameters each step, score against GT. This is cheap, parallel, deterministic, and **can use real data**. Wrap it as a Gymnasium env; train PPO (Stable-Baselines3); export to ONNX; run in C++ with onnxruntime (<1 ms).
- **Baselines (essential):** (1) default params, (2) best fixed params from a grid/Bayesian search, (3) rule-based adapter (SuperLoc-style degeneracy thresholds), (4) the DOA approach if reproducible. If RL doesn't beat (2) and (3), say so. An honest negative with a good analysis still makes a strong showcase.

### RL-B (stretch): active relocalization
When the floor or pose belief is ambiguous (identical floors, after a kidnapping), a policy chooses short motions (rotate, approach a distinctive area) to reduce belief entropy fastest. Reward = entropy reduction − time. This needs closed-loop sim: Gazebo headless instances, or Isaac Lab for massive parallelism if you have an NVIDIA GPU.

### Supervised (not RL): transition classifier
Classify stairs / ramp / elevator / none from IMU + barometer windows with a small 1D-CNN/GRU. Labels come for free from sim and from StrataSLAM's heuristic classifier on real bags. Compare against StrataSLAM's thresholds. It slots in as an optional replacement for FloorManager's rules.

---

## 5. Simulation and benchmark plan

### 5.1 Simulation (Gazebo Harmonic + ROS 2 Jazzy)
- **Worlds:** start from the community GZ two-floor elevator model. Build a 4–5 floor procedural building generator (Python → SDF) with stairs, a ramp, an elevator, **two identical floors**, a glass corridor, and a long featureless corridor (degeneracy). Randomize textures, lighting, furniture and people for domain randomization.
- **Robot:** diff-drive base with a 3D LiDAR (gpu_lidar, 16–32 channels), stereo or RGB-D camera, IMU, and barometer (gz-sim provides an air-pressure sensor and an elevator system; verify both on Harmonic first). Add a legged/hand-held profile for stairs, or treat stairs as a scripted trajectory, since wheeled robots can't climb.
- **Ground truth:** gz pose publisher → TUM-format trajectories, floor labels, transition timestamps.
- **Also reuse** StrataSLAM's synthetic scenarios S01–S17 as fast unit benchmarks in CI.
- **Scenario suite** (each a recorded bag + GT, doubling as RL training data): S-corridor, S-elevator-up/down, S-stairs, S-identical-floors, S-kidnap, S-crowd, S-glass, S-long-run (30 min, 5 floors).

### 5.2 Real data
- **Elevator-LIO dataset** (CC BY 4.0): Livox MID-360 + camera, 20 sequences, 79 elevator rides. Main real elevator test; GT is weak (terminal vertical error), so report floor-ID accuracy and vertical error.
- **Kaveti et al. multi-floor indoor dataset:** 128-channel LiDAR, 7 cameras + ZED, IMU, multi-floor. Main real LiDAR + camera test.
- **KITTI / TUM:** sanity checks only (single floor).
- **Optional own rig** (if hardware allows): Livox MID-360 (has an IMU) + RealSense D435i/ZED + BMP388 barometer, with AprilTag checkpoints on each floor for GT.

### 5.3 Metrics and baselines
| Metric | Tool |
|---|---|
| ATE / RPE | `evo` |
| Floor-ID accuracy, transition detection F1, time-to-correct-floor | own scripts |
| Relocalization success rate, time to recover, false relocalizations | own scripts |
| Latency per scan, CPU %, RAM | `ros2 topic delay`, psutil |
| Divergence count per hour | own scripts |

**Baselines:** lidar_localization_ros2 with manual map switching; FAST_LIO_LOCALIZATION2; Nav2 AMCL per floor (2D); StrataSLAM (mapping accuracy); FAST-LIVO2 (odometry drift reference). **Ablations:** −floor HMM, −transition-zone prior, −camera reloc, −VIO seed, −RL (fixed params), −barometer.

---

## 6. Repository layout (colcon workspace)

```
major_slam_ws/
├── storeyloc.repos            # vcs import: StrataSLAM, lidar_localization_ros2, ndt_omp_ros2, small_gicp
├── src/
│   ├── storeyloc_msgs/        # FloorBelief, RelocRequest, PolicyAction …
│   ├── storeyloc_map_server/  # reads StrataSLAM map v1 + storeyloc.yaml, per-floor cache
│   ├── storeyloc_floor_belief/# HMM over floors with transition graph
│   ├── storeyloc_vio/         # ESKF ported from Stereo-inertial-slam, stereo_depth adapter
│   ├── storeyloc_reloc/       # Scan Context + BoW/PnP → GICP verification
│   ├── storeyloc_policy/      # onnxruntime C++ inference node
│   ├── storeyloc_bringup/     # launch: map / localize / demo, Nav2 params
│   ├── storeyloc_sim/         # gz worlds, building generator, robot URDF, scenario recorder
│   ├── storeyloc_rl/          # Python: Gymnasium bag-replay env, PPO training, ONNX export
│   └── storeyloc_bench/       # evo wrappers, metrics, plots, report tables
├── docker/                    # dev + demo images
├── docs/                      # this plan, architecture, results, ADRs
└── .github/workflows/         # build, test, sim smoke test, nightly benchmark
```

---

## 7. Milestones (≈ 20 weeks part-time; adjust to your semester)

| Phase | Weeks | Deliverable | Done when |
|---|---|---|---|
| 0. Setup | 1 | Workspace, `.repos`, Docker, CI; StrataSLAM + lidar_localization_ros2 build on Jazzy | Both upstream test suites pass in CI |
| 1. Sim world | 2–3 | Building generator, robot with all sensors, GT recorder, 4 scenarios | Bags + GT recorded; StrataSLAM maps a 3-floor sim building |
| 2. Single-floor localization | 4–5 | Map server reads StrataSLAM maps; lidar_localization_ros2 localizes on one floor | ATE < 10 cm on S-corridor in sim |
| 3. Multi-floor | 6–8 | Floor HMM + transition graph, per-floor map cache, elevator-exit relocalization | Correct floor > 99% of the time across elevator/stairs scenarios; recovery < 2 s after door opens |
| 4. VIO + camera reloc | 9–11 | ESKF node, stereo depth adapter, BoW/PnP reloc, degeneracy-aware weighting | Kidnap recovery > 90%; corridor ATE better than LiDAR-only |
| 5. Benchmark v1 | 12 | Full metric suite, baselines, real datasets | First results table + plots |
| 6. RL-A | 13–16 | Bag-replay env, PPO training, ONNX node, baselines incl. rule-based | Ablation table vs fixed/rule-based params |
| 7. Showcase | 17–18 | Demo videos, README, project page, Nav2 multi-floor demo | `docker compose up demo` works on a clean machine |
| 8. Stretch | 19–20 | RL-B active relocalization or transition classifier; upstream PRs; tech report on arXiv | PRs opened; report written |

---

## 8. Showcasing results

- **README hero GIF:** split screen of Gazebo, RViz/Rerun with the per-floor map, and a live floor-belief bar chart while the robot rides the elevator.
- **Videos:** (1) map → save → localize, (2) elevator ride with floor switch, (3) kidnapped-robot recovery using the camera, (4) identical floors: baseline gets the floor wrong, ours gets it right, (5) RL policy vs fixed params in a degenerate corridor, with covariance ellipses.
- **Results page:** tables (ATE/RPE, floor accuracy, recovery time, CPU) and plots (trajectory overlays per floor in 3D, error vs time with transition events marked, RL learning curves, ablation bar charts).
- **Reproducibility:** pinned Docker images, `make bench` regenerates every table, released bags + GT + trained ONNX policy.
- **Visibility:** GitHub Pages project site, a short arXiv tech report, a ROS Discourse post, upstream PRs (StrataSLAM localize mode, lidar_localization_ros2 Hessian diagnostics/map cache). Upstream contributions are the strongest signal for your profile.

---

## 9. Risks and mitigations

| Risk | Mitigation |
|---|---|
| StrataSLAM is 3 weeks old; API/format may change | Pin a commit; isolate behind `storeyloc_map_server`; track map format version |
| Gazebo elevator/barometer support on Harmonic is weaker than expected | Fallback: scripted vertical teleport + synthetic barometer from GT z with noise |
| Wheeled robot can't climb stairs | Hand-held/legged sensor profile or scripted trajectories for stair scenarios |
| RL doesn't beat tuned params | Rule-based baseline already in place; report honestly; RL-B still showcases learning |
| Real multi-floor GT is weak | Use floor-ID + checkpoint metrics on real data, full ATE only in sim |
| No NVIDIA GPU | RL-A trains on CPU via bag replay; Isaac Lab only for the RL-B stretch |
| Scope creep | Phases 0–5 are a complete, showcase-worthy project even without RL |

---

## Sources
- StrataSLAM: https://github.com/EasyNavigation/StrataSLAM · announcement https://discourse.openrobotics.org/t/strataslam-open-source-multi-floor-slam-for-ros-2-stairs-elevators-ramps-identical-floors/59649
- lidar_localization_ros2: https://github.com/rsasaki0109/lidar_localization_ros2
- Stereo-inertial-slam: https://github.com/ekrrems/Stereo-inertial-slam
- S-Graphs 2.0: https://arxiv.org/html/2502.18044v2 · MUFE: https://github.com/donghwijung/MUFE · MuNES: https://github.com/donghwijung/MuNES
- Elevator-LIO: https://huggingface.co/papers/2605.24495 · dataset https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset · Elevator-VIGS: https://arxiv.org/pdf/2609.23491
- Multi-floor indoor dataset (Kaveti et al.): https://arxiv.org/html/2306.08522 · Barometric floor recognition: https://arxiv.org/html/2601.02184
- FAST-LIVO2: https://arxiv.org/pdf/2408.14035 · resource-constrained variant: https://arxiv.org/pdf/2501.13876 · R3LIVE++: https://arxiv.org/pdf/2209.03666
- SuperLoc: https://arxiv.org/html/2412.02901v1 · cross-modal visual relocalization in LiDAR maps: https://export.arxiv.org/pdf/2412.01299
- DOA (DRL degeneracy): https://arxiv.org/html/2507.19742v1 · ARMOR: https://arxiv.org/html/2504.19624v1 · PUL-SLAM: https://arxiv.org/html/2511.04180v2 · Isaac-Lab active SLAM: https://arxiv.org/pdf/2603.25834
- Lidar_nav2_ws global relocalization: https://dev.to/_pipo/from-blind-startup-to-global-relocalization-building-a-ros-2-3d-lidar-navigation-system-dho
- GZ two-floor elevator model: https://discourse.openrobotics.org/t/new-gz-sim-model-two-floors-with-an-elevator/43765
