# StoreyLoc

**A robot that always knows where it is — and which floor it is on — inside a multi-storey building.**

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![License](https://img.shields.io/badge/license-Apache--2.0-blue)

![StoreyLoc demo: the robot climbs the stairs to the top floor, takes the elevator to the middle floor and walks back down](docs/media/storeyloc_demo.gif)

*The robot (red = true position, green = StoreyLoc's estimate) walks up two flights of stairs, rides the elevator down one
floor and takes the stairs back to the ground floor. The panel shows the floor StoreyLoc believes it is on (replay at 8×).*

**🎬 [Watch the 6-minute explainer video](https://github.com/Aradhy22/storeyloc/releases/tag/v1.0)**

## In plain words

GPS does not work indoors, so a robot finds its position by matching what its laser scanner (LiDAR) sees against a map.
In a building with **identical floors** that breaks down: every floor looks the same, elevators move the robot while the view
stays still, long empty corridors give the scanner nothing to hold on to, and a robot that gets picked up and moved has to
notice and find itself again.

**StoreyLoc** solves this for a robot that has mapped the building once. It combines a laser scanner, a camera, an inertial
sensor and a barometer, and it:

- knows **which floor** it is on, and only lets the floor change at **stairs and elevators**;
- re-finds itself within a fraction of a second after **every stair climb and elevator ride**;
- stays accurate in a **300 m featureless tunnel**, where laser-only localization drifts tens of metres;
- keeps **several guesses** when lost and accepts one only after strict checks.

| Highlight (simulation) | Result |
|---|---|
| Position error, one floor | **1.7 cm** |
| Position error, three floors with stairs and elevator (held-out run) | **4.6 cm**, 0 losses, back on track in **0.02-0.08 s** after every ride |
| 300 m featureless tunnel | **0.24 m** vs **42.5 m** for the best laser-only setup |
| Recovering from being kidnapped (held-out set s11) | **13 / 15** trials (strict target 14 / 15 not yet met) |

Built with **ROS 2 Jazzy**, **C++** and **Python**, tested in **Gazebo Harmonic** with a generated three-floor building, and
evaluated with frozen, one-shot held-out tests. Everything so far is **simulation only**.

---

## Why this is hard

| Problem | What goes wrong | What StoreyLoc does |
|---|---|---|
| **Identical floors** | One LiDAR scan fits every floor equally well | A floor estimator (barometer + IMU + Bayes filter) that may only change floor **inside a mapped stairwell or elevator zone**, so drift cannot flip it in a corridor |
| **Stairs and elevators** | In a moving cabin the scene stays still, so odometry breaks | Scans are gated during a ride; at the exit a small local search re-finds the robot on the new floor |
| **Featureless corridors** | Scan matching slides along the corridor | GICP Hessian degeneracy detection; the degenerate direction keeps the visual-inertial (VIO) estimate |
| **Kidnapped robot / cold start** | A single wrong guess gets accepted | Several hypotheses from LiDAR and camera place recognition, carried by VIO, re-scored on every scan, accepted only with strict checks |

Open-source projects we studied either map multi-floor buildings but cannot localize in the saved map, localize on a single
floor with LiDAR only, or only estimate odometry (see [docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md) section 2). StoreyLoc
combines saved-map, multi-floor, LiDAR + camera localization with automatic floor switching.

## How it works

```mermaid
flowchart LR
  subgraph Sensors
    L[LiDAR 32x1024, 10 Hz]
    C[RGB-D camera 640x480, 15 Hz]
    I[IMU 200 Hz]
    B[Barometer 20 Hz]
  end
  subgraph Map["1 - Map once (StrataSLAM)"]
    M1[one map per floor]
    M2[stair and elevator zones]
    M3[1,457 camera keyframes]
  end
  subgraph Loc["2 - Localize (StoreyLoc)"]
    FB[floor estimator]
    SM[scan matcher - GICP]
    CO[coordinator]
    CR[camera relocalization]
    VIO[visual-inertial odometry]
  end
  L --> SM
  C --> CR
  C --> VIO
  I --> VIO
  I --> FB
  B --> FB
  Map --> SM
  Map --> CR
  Map --> FB
  FB --> CO
  SM --> CO
  CR --> CO
  VIO --> CO
  CO --> OUT[pose + floor]
```

- **Mapping** uses [StrataSLAM](https://github.com/EasyNavigation/StrataSLAM), with a local patch so it handles stairs. It
  produces per-floor maps and the transitions between floors. StoreyLoc adds per-floor reference pressures, stair and
  elevator zones, and an offline **visual keyframe database** (ORB + bag of words, 1,457 keyframes).
- **Scan matching** uses [lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) (SMALL_GICP + IMU),
  with a local patch for degeneracy detection and solution remapping.
- **Floor estimator** (`storeyloc_floor_belief`): a Kalman filter on height plus a Bayes filter over floors. Floor changes are
  hard-gated by the mapped zones, with barometer drift anchoring.
- **Coordinator** (`storeyloc_multifloor`): scan gating during rides, exit relocalization, wrong-pose detection, and
  hypothesis tracking that is accepted only when it fits tightly, beats every rival and is confirmed by motion or the camera.
  It also applies three safety rules from Phase 4.
- **VIO** (`storeyloc_vio`): an 18-state error-state Kalman filter, ported from
  [Stereo-inertial-slam](https://github.com/ekrrems/Stereo-inertial-slam) (MIT), fed by RGB-D visual odometry (`storeyloc_vo`).

## Results (simulation)

| Phase | Test | Result | Target | Details |
|---|---|---|---|---|
| 2 | One floor, separate test run | **1.7 cm** ATE (RMS) | < 10 cm | [phase2.md](docs/results/phase2.md) |
| 3 | Three floors through stairs and elevator, held-out run s09 | **4.6 cm** ATE, 0 lost, relocalized **0.02-0.08 s** after each of 6 rides; baselines 50.2 / 99.8 cm | < 10 cm, recovery < 2 s | [phase3.md](docs/results/phase3.md) |
| 3 | Floor correct (strict definition) | **97.7 %** (tolerant: 100 %) | 99 % | not met (strict) |
| 4 | Degenerate 300 m tunnel, held-out | **0.238 m** fused vs **42.5 m** best LiDAR-only (mean of 3) | fused < LiDAR-only | **PASS** |
| 4 | Kidnap recovery, held-out set s11 | **13 / 15**, accepted by the project owner; other held-out sets 12/15 (s10) and 9/15 (s12) | 14 / 15 | strict frozen bar not met on any set ([phase4.md](docs/results/phase4.md)) |
| demo | New run s13 (not held-out): ground to top by stairs, elevator to the middle floor, stairs to ground | 4.6 cm RMS on that stretch; every ride relocalized within 0.06 s | - | see below |

**How the tests are run.** Ground truth is used only for scoring. Every held-out run is frozen with a sha256 manifest of code,
parameters, maps and trials, runs **once**, and is never used for tuning. A spent set becomes development data. Failures are
reported as failures. The kidnap write-up explains the remaining weakness: failures happen deep inside rooms the mapping run only
saw from the doorway, where camera matches are rarely right and the safety rules (active near map keyframes) do not watch.

The demo run s13 (`src/storeyloc_sim_driver/scenarios/s13_demo_journey.yaml`) is a new recording made for the explainer video.
Over the whole run the ATE is 15.3 cm, because of one 0.3 s lost episode (max 6.2 m) during a stair descent in the prelude,
before the shown stretch. On the shown stretch (sim 236-486 s) it is 4.6 cm RMS (max 10.6 cm). Floor accuracy is 96.2 % strict and 100 % tolerant.

![Demo run s13 in RViz with the floor-status panel](docs/media/storeyloc_hero.jpg)

![Kidnap recovery](docs/media/storeyloc_kidnap.jpg)

## Simulation

- **Building**: generated by `storeyloc_sim/scripts/generate_building.py` from a config file, and byte-identical every time.
  It has three identical floors of 40 x 25 m with 10 rooms each, a real 20-step stairwell, and an elevator (a cabin on a
  prismatic joint). There are also a 100 m corridor and a 300 m tunnel world for the degeneracy tests.
- **Robot**: a sensor rig on a 4-joint gantry that follows scripted routes, so the IMU is consistent and ground truth is exact.
  It carries a 32x1024 LiDAR at 10 Hz, an RGB-D camera at 640x480 and 15 Hz, an IMU at 200 Hz and a barometer at 20 Hz.
- **Recordings**: 22 rosbags (mcap) with ground truth. Recordings are not stored in git.

![How the building is generated](docs/media/storeyloc_building.jpg)

*Schematic from the explainer video: the generated stairwell and elevator.*

## Repository layout

| Path | What it is |
|---|---|
| `src/storeyloc_sim` | Building / corridor generators, Gazebo worlds, simulation launch |
| `src/storeyloc_sim_driver` | Scripted scenario driver (walk / stairs / elevator), ground-truth recorder, scenarios |
| `src/storeyloc_map_server` | Loads StrataSLAM maps and serves one floor at a time |
| `src/storeyloc_floor_belief` | Floor estimator (barometer + IMU + zone-gated Bayes filter) |
| `src/storeyloc_multifloor` | Floor coordinator: gating, exit relocalization, hypothesis tracking, safety rules |
| `src/storeyloc_reloc` | Camera relocalization (ORB, bag of words, PnP-RANSAC) and the visual keyframe database tools |
| `src/storeyloc_vo`, `src/storeyloc_vio` | RGB-D visual odometry and the ESKF visual-inertial odometry |
| `src/storeyloc_localization` | Launch files, configs, evaluation scripts, trial runners |
| `src/storeyloc_interfaces`, `src/storeyloc_viz` | Messages; visualization helpers |
| `patches/` | Local patches to StrataSLAM (stairs) and lidar_localization_ros2 (degeneracy) |
| `storeyloc.repos` | Pinned upstream sources (imported into `src/upstream/`) |
| `docs/` | Project plan and per-phase results with every caveat |
| `docker/`, `.github/workflows/` | Dev / CI container and CI workflow |

The code is C++ and Python: about 23,000 lines across 11 packages. `scripts/test.sh` runs 798 tests across the workspace,
upstream packages included (0 failures, 16 skipped).

## Quickstart (Ubuntu 24.04 + ROS 2 Jazzy)

```bash
scripts/import_sources.sh   # vcs import + verify pinned SHAs (needs python3-vcstool)
scripts/setup_deps.sh       # apt + rosdep
scripts/build.sh            # colcon build (JOBS=N to override parallelism)
scripts/test.sh             # colcon test + results
```

Docker:

```bash
docker compose -f docker/compose.yaml run --rm dev    # interactive shell, repo mounted at /ws
docker compose -f docker/compose.yaml run --rm ci     # build + test
```

The dev container keeps its own `build/`, `install/` and `log/` in named volumes. Import sources on the host first.

### Record a scenario and localize it

```bash
# record a scripted run in Gazebo (rosbag + ground truth)
scripts/record_scenario.sh three_floor_identical src/storeyloc_sim_driver/scenarios/s13_demo_journey.yaml data/sim/three_floor_identical/s13
# localize it against a saved StrataSLAM map and evaluate (full mode: hypotheses + camera + VIO)
src/storeyloc_localization/scripts/run_multifloor.sh data/sim/three_floor_identical/s13 data/maps/p3_s06b data/results/s13 0 \
  reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true visual_db:=$PWD/data/maps/p3_s06b_visual
# replay the result in RViz
scripts/show_multifloor.sh data/results/s13 data/sim/three_floor_identical/s13 4
```

Maps, recordings and results live under `data/`, which is not tracked. The phase write-ups describe how each was made.

## Limitations and next steps

- Simulation only, one building, no dynamic obstacles, idealised sensors (see each phase write-up for the full list).
- Kidnap recovery misses the strict 14/15 bar. The next steps are mapping inside rooms and closing the safety-rule radius gap.
- Planned next: benchmarks on real public multi-floor datasets, and a learned policy that adapts the localizer
  ([docs/PROJECT_PLAN.md](docs/PROJECT_PLAN.md)).

## License and credits

Apache-2.0 (see `LICENSE`). Built on [StrataSLAM](https://github.com/EasyNavigation/StrataSLAM) (Apache-2.0),
[lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) (BSD-2-Clause, bundles `bbs3d` under MIT),
[ndt_omp_ros2](https://github.com/rsasaki0109/ndt_omp_ros2) (BSD-2-Clause), and an ESKF ported from
[Stereo-inertial-slam](https://github.com/ekrrems/Stereo-inertial-slam) (MIT, see `src/storeyloc_vio/THIRD_PARTY_NOTICES.md`).
