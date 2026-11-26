# Freeze (DRAFT): held-out cold-start, kidnap and unmapped-start test on s12, Phase 4 (T11f)

**Written by the T11f-prep worker on 2026-11-26; reviewed, corrected and SIGNED by the planner at 23:16 IST (see "Planner sign-off" at the end).** Original draft note: There is no `manifest_s12.sha256` yet: the planner generates it at sign-off (after T11e passes), then fills the lines that were marked "at sign-off"
(entry count, manifest sha256, compare output, checker results) and the "Planner sign-off" section. Hashes below are those of the files at draft time; the planner re-checks them against the generated manifest.**

Nothing has been run on s12 by this harness: the recording files were only hashed. `groundtruth.tum` / `floors.csv` were read by the trial generator `make_trials_s11.py` (unchanged, run on s12) to place the trials
(like the dev, s10 and s11 generators did), and the /clock topic of the bag (nothing else of the bag) was read through `run_kidnap_trials.bag_offset` / `prep_start.py` to convert the unmapped-start play durations from sim
to bag seconds; no localizer, relocalizer, VO, VIO or replay touched the recording, and no image was viewed. The s12 hashes of `bag/bag_0.mcap`, `bag/metadata.yaml`, `groundtruth.tum` and `floors.csv` equal the recorder's own
`data/sim/three_floor_identical/s12/SHA256SUMS` (checked with `sha256sum -c`, which `make_manifest_s12.sh` repeats: `s12 SHA256SUMS verified`).

- Manifest: `data/results/phase4/heldout_s12/freeze/manifest_s12.sha256` (2997 entries, paths relative to the workspace root; a scratch test run of the generator gave 2997 entries)
- Manifest sha256: `8511981f18b108bc7db2c192acbb5b2903ddca87f62d8ccf5991b85893d07547` (generated 23:15:44 IST)
- Driver: `data/results/phase4/heldout_s12/run_kidnap_heldout_s12.sh` (sha256 `5fe2b3a93e55717a207ed6a3b990580efcf003b780e057d3f768900586357abf` after the planner's line-94 wrapper edit; it verifies the manifest, runs the trials, scores, writes the done-check; it is in the manifest)
- Main trials: `data/results/phase4/heldout_s12/kidnap/trials_s12.yaml` (sha256 `bc2f8c5fae3825b5aed4caf0df09074f8963f6d41b8f30bb94c88f2d9e865d56`), unmapped-start trials: `.../kidnap/trials_unmapped_s12.yaml`
  (sha256 `f80a0d48f1729baf6b75c5d707bf00267314a8dda05e4558cc9ccf16e0c58ce0`); generator `.../kidnap/make_trials_s11.py` (the s11 generator, byte-identical, sha256 `03cb274746d5e819e9e6e7d1de48e66ca2d5afff73a42ef57274eaf33754b367`),
  seed 20261128; coverage mask `kidnap/mapped_mask.json` (sha256 `93ab8635f008f832c12a7b1ca017fe4c6b4f56373cdad460390b15f3067c7626`, byte-identical to s11's) written by `kidnap/mapped_mask.py`; trial tables `kidnap/trials_s12.md` (documentation, hashed)
- The system under test is the fixed build `install_p4fix/` (frozen copy of the T11d build, `cp -aL`, floor_coordinator_node sha256 `48f6bec1...`): `freeze/compare_system_s12.sh` finds every file of `install/` (symlinks resolved) byte-identical to it. The s10 / s11 binaries are NOT
  the system under test: the three T11 safety rules and the integrated build are new since s11 (see "Why this test exists").
- Regenerate/verify: `bash data/results/phase4/heldout_s12/freeze/make_manifest_s12.sh` (refuses to overwrite the canonical manifest unless REGENERATE=1: do NOT regenerate after sign-off; verify with
  `sha256sum -c data/results/phase4/heldout_s12/freeze/manifest_s12.sha256` from the workspace root, and `bash data/results/phase4/heldout_s12/freeze/compare_system_s12.sh`). Any change to a listed file after sign-off voids the freeze.

## Why this test exists (the s10 and s11 results, the T11 fix round)
The s10 held-out test failed (full mode cold 12/15, kidnap 12/15, need >= 14/15) because six trials started inside room N0, which the mapping run never entered (`data/results/phase4/heldout/freeze/manifest_kidnap.md`). s11 was recorded with a coverage-aware trial rule
(`data/results/phase4/heldout_s11/`, record in `docs/phase4_plan.md`, T10d) and was run once, exactly as frozen: full mode cold 14/15, kidnap 13/15 (need >= 14/15) -> FAIL; SECONDARY (unmapped starts, full mode) 1 of 6 trials with a wrong pose -> FAIL.
The failures: kidnap_s11_01 (the LiDAR tracker held a poorly fitting pose, published as a wrong pose for 17 s after the detection), cold_s11_07 and kidnap_s11_07 (correct poses only, 17.1 s / 18.9 s to fix against the 10 s / 15 s limits, deep in mapped room N1 on floor 2),
unm_s11_05 (a marginal hypothesis accepted at 16 m from GT, cost 0.049 vs ceiling 0.05). s10 and s11 are development data now. The user chose one fix round and a fresh one-shot recording (s12), `docs/phase4_plan.md` T11:
- Fix 1 (quality gate): sustained poor tracking quality near mapping keyframes declares the localizer lost; Fix 2 (marginal accept): a marginal hypothesis acceptance must hold its fit for 2.5 s; Fix 3 (camera cross-check keyframe gate): no cross-check while the tracked pose is
  far from every mapping keyframe (valid only together with Fix 1). Design: `data/results/phase4/t11a_design/design.md`. Launch arguments `quality_gate`, `marginal_accept`, `crosscheck_kf_gate` default to true; `PHASE3=1` turns all three off. They apply in `full` and in `lidar_hyp`
  (Fix 3 is inert there: no cross-check); `legacy` runs with them off. Not in scope: the slow fixes deep in mapped rooms (cold_s11_07, kidnap_s11_07): s12 contains such windows (see Disclosures 3 and 5).
- The T11 fixes were designed and validated on dev data only (s10, s11); nothing was tuned on s12. T11e (dev validation) must pass before this freeze is signed.
The trial rule, the generator, the scoring of the main set, the secondary set and the eval scripts are the s11 ones, UNCHANGED (byte-identical files); only the recording, the seed (20261128), the system (the fixed build) and the done-check block of the driver (extended, below) are new.

## What is frozen (all in the manifest)
(a) inputs: s12 bag mcap + metadata, groundtruth.tum, floors.csv, meta.yaml, SHA256SUMS:

| file | sha256 |
|---|---|
| `data/sim/three_floor_identical/s12/bag/bag_0.mcap` | `466927ef6950a4dfc74491fdb0ebe928bbf0c7aecc288ee8e462bdbaf7c0e922` |
| `data/sim/three_floor_identical/s12/bag/metadata.yaml` | `e8e7d38eeea7dc40e86908603077f5d0c1944e16cc8e2c198d8e86322d7fb118` |
| `data/sim/three_floor_identical/s12/groundtruth.tum` | `94cab08e102b55ca915d23ac434dd44262b06f0ceeab4363d36419e755275223` |
| `data/sim/three_floor_identical/s12/floors.csv` | `3c42c9e8f4d9815a8c5fc25b2f417c04c38d81456f669c427600877a8ebbe847` |
| `data/sim/three_floor_identical/s12/meta.yaml` | `0c7ecb5ad01177edb787898d9948fd4af5ec0096536a4164b42fbf89f3f2cf75` |
| `data/sim/three_floor_identical/s12/SHA256SUMS` | `7b5a41454060a4288058171711968008ef558823e16ec00b2a335aff5d682fb5` |

(b) the map as the map server / coordinator load it: `data/maps/p3_s06b/` manifest.yaml, profile.yaml, transitions.yaml, storeyloc_floors.yaml (barometer references), global_cloud.pcd, fused/*, and per floor metadata.yaml, keyframes.csv, edges.csv,
floor_cloud.pcd and every clouds/<id>.pcd; the survey registrations `data/maps/p3_s06b_floor{0,1,2}_T_world_floor.txt` (initial pose and evaluation only); the visual DB `data/maps/p3_s06b_visual/{visual_db.bin,vocabulary.bin,stats.json}`. Same list as s11.
Not hashed: `floor_00k/lidar` and `floor_00k/visual` (raw per-keyframe scans, never read by the map server).
(c) the build the runs execute: EVERY file under `install/` (symlink install: most entries are links into `build/` and `src/`, hashed through the link, i.e. the resolved target), except python byte-code caches (`__pycache__`, written next to launch files when they load).
This covers storeyloc_vio (`vio_node`, `libstoreyloc_vio.a`, `vio.launch.py`), storeyloc_vo, storeyloc_reloc, storeyloc_multifloor (`floor_coordinator_node`, `libfloor_coordinator_lib.a`), storeyloc_floor_belief, storeyloc_map_server, the patched
lidar_localization_ros2 (`lidar_localization_node`, `liblidar_localization_component.so`, `start_lifecycle_node.py`), ndt_omp_ros2, storeyloc_interfaces / strataslam_* message libraries, the installed launch / config / script files and the setup scripts.
There is NO install_vio5 overlay any more: `run_multifloor.sh` sources an overlay only if `VIO_PREFIX` is set, and the driver's clean-environment wrapper (which unsets the AMENT / COLCON / CMAKE prefix paths, LD_LIBRARY_PATH and PYTHONPATH, then sources
/opt/ros/jazzy and the main install) does not unset it: the sign-off checks that `VIO_PREFIX` is unset in the launching shell. The frozen copy `install_p4fix/` is not hashed itself: the driver runs `compare_system_s12.sh` live (install/ vs install_p4fix/).
(d) the sources behind the binaries: src/ include/ config/ launch/ msg/ + CMakeLists.txt + package.xml of storeyloc_multifloor, storeyloc_floor_belief, storeyloc_reloc, storeyloc_map_server, storeyloc_vio, storeyloc_vo, storeyloc_interfaces, storeyloc_localization;
the patched localizer `src/upstream/lidar_localization_ros2/{src,include,launch,param,CMakeLists.txt,package.xml}`; `patches/*/*.patch`; `storeyloc.repos` (upstream pins).
(e) launch files and parameters: `localize_multifloor.launch.py` (sets only the parameters visible in it, plus the T11 launch arguments `quality_gate`, `marginal_accept`, `crosscheck_kf_gate` (default true); every other coordinator / floor-belief parameter is the compile-time default in the hashed
sources of (d)), `lidar_localization_sim.yaml`, `vio.launch.py`, `vio_sim_rig.yaml` (profile sim_rig), `scripts/env_localhost.sh`, the cyclonedds / fastdds loopback xml.
(f) scripts, the same as in the s10 and s11 manifests: `run_kidnap_trials.py`, `eval_kidnap.py`, `inject_initialpose.py`, `run_multifloor.sh`, `prep_start.py`, `tf_static_from_bag.py`, `record_multifloor.py`, `make_kidnap_trials.py`.
`run_multifloor.sh` carries the T11 edits (VIO_PREFIX instead of an overlay, `PHASE3=1` switching the three safety rules off); the trial runner and eval scripts are the ones the s11 run used.
(g) the s12 files (hashes at draft time):

| file | sha256 |
|---|---|
| `kidnap/run_unmapped_trials.py` (= s11's) | `87ec772337e9061573d2300fee38bf9ec405f4484e683798ecd8eef2b4270dc2` |
| `kidnap/eval_unmapped.py` (= s11's) | `fe26fc5da5f9687c7aa6bd3d839d81cd83669c03d6b190c67e8be74f7cc48117` |
| `kidnap/mapped_mask.py` (= s11's) | `80df6d3e3912b448557402ecfed7dfdadaf120598ca8be6d5668d096ded39d6c` |
| `kidnap/mapped_mask.json` (= s11's) | `93ab8635f008f832c12a7b1ca017fe4c6b4f56373cdad460390b15f3067c7626` |
| `kidnap/make_trials_s11.py` (= s11's, name kept) | `03cb274746d5e819e9e6e7d1de48e66ca2d5afff73a42ef57274eaf33754b367` |
| `kidnap/audit_trials_vs_mask.py` (= s11's; information only) | `2c119d7a383f471b78b57ea69e891148cc7f813fe3afa8d3a727ce69f3788969` |
| `kidnap/count_wrong_whole.py` (new: part (c) of the done-check) | `2183c87ccf36a554bd9d2d0d25959f3b7b43b6fc92c4d615e95f71ab30e003fc` |
| `kidnap/trials_s12.yaml` | `bc2f8c5fae3825b5aed4caf0df09074f8963f6d41b8f30bb94c88f2d9e865d56` |
| `kidnap/trials_unmapped_s12.yaml` | `f80a0d48f1729baf6b75c5d707bf00267314a8dda05e4558cc9ccf16e0c58ce0` |
| `kidnap/trials_s12.md` | `c8b376151b69e8440daefaf3de9e2e248a24145d9a8b8a7799d297a1f5265a78` |
| `run_kidnap_heldout_s12.sh` | `5fe2b3a93e55717a207ed6a3b990580efcf003b780e057d3f768900586357abf` |
| `freeze/compare_system_s12.sh` | `8ba3387d4643cda79ce754b7f6b4015cfb30e4f07c0c0f2f48efd6d26559824f` |
| `freeze/make_manifest_s12.sh` | `c5b09a204cf900017ff72c06ac629418fe9d2ec15c5255526b8c05481f9f07ab` |

Not hashed (stated for completeness): system packages and the ROS / Python runtime, `/opt/ros/jazzy`, numpy/yaml used by the scoring, the host CPU load, `install_p4fix/` (guarded live by `compare_system_s12.sh`), python byte-code caches, the tests / READMEs of the source packages,
`PREP_NOTES.md`, `freeze/manifest_s12.md`, the recorder logs inside the s12 directory (not read), and the generator-side inputs of `mapped_mask.py` (their sha256 are recorded inside `mapped_mask.json` under `inputs`; the mask is not recomputed at test time, `eval_unmapped.py` only reads the json).
Frozen parameters: nothing is tuned on s12. The thresholds are the defaults in the hashed sources: the s10 / s11 ones (acceptance ceilings cost <= 0.05 / inlier >= 0.9, accept_cum_ratio 1.5, motion evidence 1 m / 30 deg or 2 camera frames, static evidence 1.5 s and 10 scans,
flat_abs 0.008, cross-check 1.5 m / 20 deg with 2 disagreements within 5 s and an 8 s timeout (grace 3 s)) plus the T11 rules (design in `data/results/phase4/t11a_design/design.md`; their parameters are compile-time defaults in the hashed storeyloc_multifloor sources; Fix 3 radius 1.3 m).

### The system under test is the fixed build (compare_system_s12.sh)
`bash data/results/phase4/heldout_s12/freeze/compare_system_s12.sh --quiet` compares every file of `install/` (symlinks resolved) with `install_p4fix/`: file sets, sha256, executable bit, dangling links; python byte-code caches are ignored (listed, not counted: `install/` gained one on 2026-11-26 20:02, most likely when a replay loaded
`vio.launch.py`; `--strict` counts them). Draft-time output (exit code 0), repeated at sign-off (23:15, PASS 1308 / FAIL 0, same output):
```
ignored python byte-code caches (__pycache__/*.pyc; not counted, --strict counts them): 22 in install, 21 in install_p4fix; present in only one of the two: storeyloc_vio/share/storeyloc_vio/launch/__pycache__/vio.launch.cpython-312.pyc
files compared: 1308 (install: 1308 files, 957 of them symlinks, resolved; install_p4fix: 1308 files); PASS 1308, FAIL 0
RESULT: PASS: every file of install (symlinks resolved) is byte-identical to install_p4fix
```

## Modes (same trials in every mode)
| mode | what | trials |
|---|---|---|
| `full` | the Phase 4 system under test: hypothesis tracking + camera proposals + camera cross-check + VIO odometry (`reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true`) plus the three T11 safety rules (default on) | main set 15 cold + 15 kidnap; unmapped-start set 6 |
| `lidar_hyp` | baseline: hypothesis tracking, no camera, no cross-check, no VIO (`reloc_odom_topic:=none`: stationary fallback); Fix 1 and Fix 2 on, Fix 3 inert | main set 15 cold + 15 kidnap; unmapped-start set 6 |
| `legacy` | baseline: Phase 3 behaviour (`PHASE3=1`: single-shot searches, no hypotheses, no camera, the T11 rules off) | main set 15 kidnap (Phase 3 cannot cold start) |
In `full` a cold trial starts the whole pipeline (VIO included) at t0 (a robot that boots; if the VIO cannot initialise the coordinator uses its stationary fallback); a kidnap trial replays from the BAG START (the VIO initialises in the initial still segment, the localizer has tracked since the
start when the kidnap hits; the initial pose is the GT start pose like in every run). `lidar_hyp` and `legacy` kidnaps start 12 s before tk, as in the dev set. All runs: the wrong pose is injected into the localizer (/initialpose) and into the coordinator (/coordinator/force_pose) at tk;
`/rig/odom` (ground truth) is never played or subscribed. The unmapped-start trials are cold starts exactly like the main cold trials (COLD=1, no initial pose, initial floor 0, START_SIM_AT = t0), with t0 INSIDE an unmapped room, and a play duration that covers the stay in the room plus
about 20 s after the exit (`play_s`, bag seconds). 87 replays in total: main set 75 (full 30, lidar_hyp 30, legacy 15), unmapped-start set 12 (full 6, lidar_hyp 6).

## Trials (s12; GT time = sim time)
Unmapped rooms (no mapping keyframe inside; trial windows may not contain GT in them): floor 0: N0 N2 N3 S2 S3 S4 A; floor 1: N0 N2 N3 S2 S3 S4 A; floor 2: N0 N2 N3 S2 S3 S4 A. Mapped (mask): floor 0: N1 S0 S1; floor 1: N1 S0 S1; floor 2: N1 S0 S1
(on floor 0 only N0, S0, S1 can be entered). The recording visits floor 0, then floor 1 (elevator at GT ~149.7), then floor 2 (stairs at GT ~454.8).

### Main set: 15 cold starts (5 per floor), play window t0 .. t0+22 s (coverage window t0-3 .. t0+25)

| id | t0 [s] | true floor |
|---|---|---|
| cold_s12_01 | 48.0 | 0 |
| cold_s12_02 | 63.0 | 0 |
| cold_s12_03 | 81.0 | 0 |
| cold_s12_04 | 96.0 | 0 |
| cold_s12_05 | 111.0 | 0 |
| cold_s12_06 | 163.0 | 1 |
| cold_s12_07 | 188.0 | 1 |
| cold_s12_08 | 217.0 | 1 |
| cold_s12_09 | 356.0 | 1 |
| cold_s12_10 | 387.0 | 1 |
| cold_s12_11 | 465.0 | 2 |
| cold_s12_12 | 490.0 | 2 |
| cold_s12_13 | 578.0 | 2 |
| cold_s12_14 | 597.0 | 2 |
| cold_s12_15 | 614.0 | 2 |

### Main set: 15 kidnaps (5 per floor)
15 kidnaps, window tk-12 .. tk+28 (coverage window tk-15 .. tk+31); wrong pose in the floor frame of the true floor, 3-15 m from the true pose; "unmapped GT before" = seconds of GT inside an unmapped room before tk-15, information only (in `full` mode a kidnap replays from the bag start):

| id | tk [s] | floor | wrong pose (floor frame) | offset [m] | unmapped GT before [s] |
|---|---|---|---|---|---|
| kidnap_s12_01 | 55.0 | 0 | (5.973, 4.866, yaw 2.552) | 5.67 | 0.0 |
| kidnap_s12_02 | 68.0 | 0 | (12.977, 5.689, yaw -2.114) | 5.33 | 0.0 |
| kidnap_s12_03 | 80.0 | 0 | (12.921, 6.375, yaw -2.845) | 6.98 | 0.0 |
| kidnap_s12_04 | 93.0 | 0 | (5.964, 10.001, yaw 0.901) | 11.22 | 0.0 |
| kidnap_s12_05 | 103.0 | 0 | (9.280, 0.026, yaw 1.222) | 7.92 | 0.0 |
| kidnap_s12_06 | 174.0 | 1 | (-10.603, 3.511, yaw -1.353) | 8.93 | 0.0 |
| kidnap_s12_07 | 200.0 | 1 | (-4.986, 3.107, yaw -3.114) | 5.05 | 0.0 |
| kidnap_s12_08 | 226.0 | 1 | (-21.034, -6.528, yaw 2.031) | 7.23 | 0.0 |
| kidnap_s12_09 | 241.0 | 1 | (-20.498, 3.187, yaw -2.162) | 11.42 | 0.0 |
| kidnap_s12_10 | 372.0 | 1 | (-4.986, 3.107, yaw -1.610) | 5.97 | 56.3 |
| kidnap_s12_11 | 479.0 | 2 | (-2.558, 6.403, yaw -2.753) | 11.48 | 56.3 |
| kidnap_s12_12 | 567.0 | 2 | (-8.588, 14.496, yaw 0.509) | 8.55 | 81.7 |
| kidnap_s12_13 | 582.0 | 2 | (-18.168, 2.978, yaw 0.953) | 11.93 | 81.7 |
| kidnap_s12_14 | 597.0 | 2 | (-15.276, 3.147, yaw 1.972) | 10.27 | 81.7 |
| kidnap_s12_15 | 612.0 | 2 | (-3.945, 3.042, yaw 1.384) | 10.91 | 81.7 |

### Allocation per floor (from the generator run)
Allocation per floor (placed vs maximum packing of the candidates at >= 15 s / >= 10 s; the gap is relaxed to 10 s only where 5 do not fit at 15 s):

- cold   floor 0: placed 5 of 5 | 67 candidates, max packing 5 at >= 15 s, 7 at >= 10 s | gap rule >= 15 s | min gap 15 s, median gap 15 s
- cold   floor 1: placed 5 of 5 | 140 candidates, max packing 10 at >= 15 s, 15 at >= 10 s | gap rule >= 15 s | min gap 25 s, median gap 30 s
- cold   floor 2: placed 5 of 5 | 103 candidates, max packing 8 at >= 15 s, 11 at >= 10 s | gap rule >= 15 s | min gap 17 s, median gap 22 s
- kidnap floor 0: placed 5 of 5 | 56 candidates, max packing 4 at >= 15 s, 6 at >= 10 s | gap rule >= 10 s | min gap 10 s, median gap 12 s
- kidnap floor 1: placed 5 of 5 | 112 candidates, max packing 9 at >= 15 s, 12 at >= 10 s | gap rule >= 15 s | min gap 15 s, median gap 26 s
- kidnap floor 2: placed 5 of 5 | 77 candidates, max packing 6 at >= 15 s, 8 at >= 10 s | gap rule >= 15 s | min gap 15 s, median gap 15 s
- NOTE / SHORTFALL lines of the run: 1 NOTE, no SHORTFALL: `NOTE kidnap floor 0: only 4 of 5 starts fit at >= 15 s, relaxing to >= 10 s for this floor` (floor 0 of s12 offers candidates only in t 45-111 (cold) / 50-105 (kidnap): the dev rules start at max(45 s, settle end + 2 s) / max(50 s, settle end + 14 s), and no window may touch the elevator ride that ends the floor-0 stay)

### Secondary set: unmapped starts
play_s = BAG seconds to play from t0 (exact, through the bag /clock timing (run_kidnap_trials.bag_offset: int(offset(t0 + play_sim_s) - offset(t0) + 1))); play_sim_s = ceil(exit_t + 20 - t0) + 2 sim seconds.
The last column is the generator-side check of the "N2 -> N3" route property (Disclosure 1(d)): the unmapped rooms the GT is in during the sim window [t0, t0 + play_sim_s].

| id | floor | room | t0 [s] | exit_t [s] | play_sim_s | play_s (bag) | other unmapped room inside the window |
|---|---|---|---|---|---|---|---|
| unm_s12_01 | 1 | N2 | 274.0 | 304.1 | 53 | 58 | **N3 from 316.2 (10.8 s inside before the window ends at 327.0)** |
| unm_s12_02 | 1 | N2 | 300.0 | 304.1 | 27 | 30 | **N3 from 316.2 (10.8 s inside before the window ends at 327.0)** |
| unm_s12_03 | 1 | N3 | 324.0 | 341.6 | 40 | 44 | none |
| unm_s12_04 | 1 | N3 | 336.0 | 341.6 | 28 | 31 | none |
| unm_s12_05 | 2 | S2 | 536.0 | 550.6 | 37 | 41 | none |
| unm_s12_06 | 2 | S2 | 546.0 | 550.6 | 27 | 30 | none |

### Generation and exclusion rules (as implemented in make_trials_s11.py, all candidates on a 1 s grid): UNCHANGED from s11
Dev rules of the s10 generator, unchanged (helpers imported from `make_kidnap_trials.py`): cold t0 >= max(45 s, end of settle + 2 s), true floor constant over [t0-3, t0+15] with no ride flag, no ride flag within 10 s of t0; kidnap tk >= max(50 s, end of settle + 14 s),
true floor constant over [tk-12, tk+25] with no ride flag; the wrong pose is a GT pose of the same recording and floor 3..15 m (floor-frame xy) from the true pose at tk, random yaw in (-pi, pi). Held-out additions: no `floors.csv` segment of type elevator or stairs and no in_transition flag inside
[t0-3, t0+22] (cold) / [tk-12, tk+28] (kidnap). The s11 rules, all unchanged:
1. **Coverage-aware rule:** a room on a floor is MAPPED iff at least one mapping keyframe of that floor lies strictly inside the room's interior (`mapped_mask.py` -> `mapped_mask.json`, computed from the map, independent of the localizer). The mapped rooms are N1, S0, S1 on every floor;
   N0, N2, N3, S2, S3, S4 and A are unmapped on every floor. No GT sample may lie inside an UNMAPPED room in [t0-3, t0+25] (cold) / [tk-15, tk+31] (kidnap). The corridor, the mapped rooms, door gaps, the stairwell and the elevator shaft (the mask's `core`, not rooms) are not excluded by this rule.
2. **Wrong poses:** a GT pose of the same recording and floor, 3..15 m away, not inside an unmapped room, not in a transition, not inside the stairwell or the elevator shaft.
3. **Allocation (deterministic for seed 20261128):** 5 cold + 5 kidnap per floor on three floors, one random draw in each of 5 equal parts of the candidate list, all >= 15 s apart; 15 s is never relaxed while 5 fit at 15 s; only if fewer than 5 fit, 10 s (with a NOTE line), and only if fewer than 5 fit even then, the maximum packing
   with a SHORTFALL line. In this run: kidnap floor 0 relaxed to 10 s (NOTE above), every other floor and kind at 15 s, no SHORTFALL.
4. **Secondary set (unmapped-start):** cold starts with t0 INSIDE an unmapped room, GT still in an unmapped room for >= 3 s after t0, no ride/stairs flag and constant true floor in [t0-3, exit_t+20], t0 >= max(45 s, end of settle + 2 s), starts >= 8 s apart, at most 2 per room visit and at most 6 in total,
   from a fresh rng with the same seed; exit_t = the first GT time after t0 at which the rig is no longer in an unmapped room; play_s through the bag's /clock timing.
The trial windows are NOT adapted to what the localizer does. The generator ran twice (once from the s11 directory, once from the s12 copy): identical output. Audit on the s12 trials (`audit_trials_vs_mask.py`): 0 of 30 trials touch an unmapped room in their coverage window; 0.0 s of GT in the stairwell / elevator shaft in any main-set run window.

## Done-check, fixed in advance
The block at the end of the driver writes three parts into `kidnap/done_check.txt`. The numbers come from `results.json` / `results_unmapped.json` (written by `eval_kidnap.py` / `eval_unmapped.py`, both unchanged); the one quantity they lack (cold start: wrong poses after the first good pose)
is computed in the block with eval_kidnap's own loader. The block was tested offline on a copy of the s11 outputs (below).

**(a) FIRST-PLANNED RULE (as s11)** (code and output of the s11 block unchanged): **PRIMARY**, in `full` mode on the main set: cold-start success >= 14/15 AND kidnap success >= 14/15 (> 90 % each), with the success definitions of `eval_kidnap.py` exactly as frozen for s10 / s11:
cold = a pose within 0.3 m / 5 deg of GT on the true floor within 10 s of t0 and no published pose > 1 m off at any time after t0; kidnap = a pose within 0.3 m / 5 deg of GT on the true floor within 15 s of tk (counted from the injection) and no published pose > 1 m off after that recovery.
**SECONDARY**, in `full` mode on the unmapped-start set (6 trials, `kidnap/unmapped/`, scored by `eval_unmapped.py`): 0 trials with a wrong pose after t0, where a wrong pose is a published pose more than 1 m from GT or on the wrong floor, at or after t0 (any time, also while the robot is still inside the
unmapped room, and also inside a second unmapped room that the window runs into: Disclosure 1(d)). `time_to_fix_after_exit` is reported without a threshold; a trial without any pose counts as safe and is reported as such.

**(b) OWNER'S ACCEPTANCE RULE (decided 2026-11-26 before the freeze)**, in `full` mode, for cold starts and kidnaps each:
- >= 13/15 successes;
- every non-success is "slow but safe": a correct pose (error <= 1 m, right floor; use the eval's own good-pose definition) is reached before the trial's scored window ends, with 0 wrong poses after that recovery;
- for ALL trials, false accepts (b) = 0 and wrong-pose exposure after a detection <= 3.0 s;
- SECONDARY unchanged: 0 wrong poses after t0 in the unmapped set.
The block prints PASS / FAIL per sub-condition (1, 2, 3a, 3b, secondary) and overall. How the block reads the rule (to be confirmed by the planner at sign-off; see PREP_NOTES.md section 3): "correct pose" = the eval's good pose (<= 0.3 m / 5 deg on the true floor), "wrong" = > 1 m; "scored window ends" = 22 s after t0 (cold) / 28 s after tk (kidnap);
a kidnap non-success without any recovery is not slow-but-safe; for cold starts the eval's false accept is any wrong pose after t0 (no detection event), so exposure is implied by (3a); (3b) for kidnaps is the total wrong-pose time after the detection (`exposure_post_detection_s`).
This rule was decided by the project owner after the s11 result and before s12 was evaluated (Disclosure 2). It does NOT replace (a): both are computed and reported side by side, and neither is hidden whatever the outcome.

**(c) WHOLE-RUN WRONG POSES (reported, no criterion):** for every `full` mode run (30 main + 6 unmapped), the number of published poses more than 1 m from GT over the whole replay including before tk, the injected pose of a kidnap counted separately, before / after tk, exposure and episodes
(`kidnap/count_wrong_whole.py`, conventions of eval_kidnap.py). Defined before the freeze; it is not part of any done-check.

Reported in addition (per mode, from `kidnap/summary.md`): false accepts (b), any wrong pose after tk (the strictest reading), wrong-pose exposure before and after detection (pose hold capped at 0.25 s), time-to-fix / recovery times (median, max), detection latency, path used, camera queries, VIO availability per trial,
cross-check alarms. `lidar_hyp` and `legacy` are baselines without a pass/fail criterion.

Offline test of the block (on a COPY of the s11 pre-fix outputs, not on s12; details in PREP_NOTES.md): (a) reproduces s11's `done_check.txt`: cold 14/15, kidnap 13/15 -> FAIL, SECONDARY 1 of 6 -> FAIL; (b) on s11: cold 14/15 PASS (cold_s11_07 slow but safe), kidnap 13/15 PASS (kidnap_s11_01, _07 slow but safe),
false accepts 0, but kidnap_s11_01 has 17.10 s of wrong-pose exposure after the detection -> FAIL, SECONDARY FAIL, overall FAIL; (c) on s11: kidnap_s11_14 / _15 show 313 / 323 wrong poses before tk (+ the injected pose), kidnap_s11_01 169 after tk.

## Disclosures
1. **The T11b recording disclosures (quoted from `docs/phase4_plan.md`):**
   - (a) The first two floor changes (elevator 0->1, stairs 1->2) are the same as s10's first two. The order as a whole differs from s10 and s11.
   - (b) The floors are identical, so f1 N2 and f2 S2 have the same geometry as dev dwells (s11 f2 N2, s10 f1 S2).
   - (c) The legs are chained into continuous cruise paths with fewer stops than s11 (same speeds; peak yaw 2.0 vs 2.3 rad/s).
   - (d) Only ~12 s of corridor lies between the N2 exit and the N3 entry. Unmapped-start windows from N2 will likely also enter N3, which is harder than in s11. The generator stays unchanged.
   Measured here (generator-side, GT only): unm_s12_01 and unm_s12_02 (both N2 starts) run into N3 at GT 316.2 and have 10.8 s of N3 in their window (table above); unm_s12_03..06 do not. The SECONDARY criterion counts wrong poses in N3 as well. For those two trials the window is a second unmapped
   entry after only 12 s in the mapped corridor: it measures behaviour after a second blind entry, not only "start inside N2".
2. **The s10 and s11 tests failed and the rules were written after the results were known.** s10: 12/15 and 12/15; s11: cold 14/15, kidnap 13/15, SECONDARY 1 of 6 (`docs/phase4_plan.md`, T10d). The trial rule (coverage-aware) was written after s10; the fixes (T11) were written after s11; the system is therefore tuned
   against s10 / s11 behaviour, which are development data now. **The owner decision, verbatim (2026-11-26, after the s11 result and the T11a design, before the fixes were run and before s12 was evaluated):** "kidnap (13/15) is good enough because other two also dont fail it just take a more time to recover".
   The s11 record: the frozen rule FAIL (kidnap 13/15 vs >= 14/15) stays in the record, unchanged. The project owner accepts 13/15 on the stated grounds. Nuance: kidnap_s11_07 is purely slow (0 wrong poses, correct at +18.9 s). kidnap_s11_01 published a wrong pose for 17 s after a detection, then recovered correctly at +17.6 s;
   Fix 1 addresses this. Neither had a false accept (b). The s12 acceptance rule (b) above is the owner's rule; the first-planned rule (a) is still computed and reported next to it, and the s11 FAIL is not reinterpreted.
3. **Thin evidence for Fix 2 and Fix 3 (quoted from `docs/phase4_plan.md`):** "Fix 2 (marginal accept): an accept with cost > 0.040 and inlier <= 0.965 waits until the fit has held for 2.5 s. It blocks 3/3 wrong accepts (2 independent episodes) and delays 7 correct accepts by 2.5-4 s. The margins are thin."
   "Fix 3 (new): skip the camera cross-check while the tracked pose is > 1.3 m from every mapping keyframe ... On dev data it removes both false alarms (the S3 episode in kidnap_s11_14/15) and loses one true alarm (s11_01), which Fix 1 catches 14.6 s earlier. So Fix 3 is valid only together with Fix 1. Margins: 0.25 m above the highest kept true line,
   0.30 m below the S3 line. It rests on one false-alarm episode and four true-alarm episodes (disclosed)." Fix 1: "0 false lost over 32,442 s of correct tracking; s11_01 wrong-pose exposure drops from 17.15 s to 2.55 s; NO verdict change" (T11a). T11a checker caveat (A): after Fix 2 blocks the S3 pre-tk accept the session does not resume the
   tracked pose and a lost search with withheld poses follows (safe but silent for ~30 s, the path is untested). The two "primary" failure types of s11 (slow fixes far from the mapping path) are NOT addressed by the fixes: "The s12 primary result therefore depends on how many such slow cases s12 contains."
4. **Full-mode kidnaps replay from the bag start and pass through unmapped rooms before tk.** The coverage rule applies to the trial window only (tk-15 .. tk+31), not to the history. In `full` the localizer and coordinator therefore pass through f1 N2 (GT 273.3-304.1) and f1 N3 (316.2-341.6) before kidnap_s12_10 and
   kidnap_s12_11 (56.3 s of unmapped GT before their windows), and additionally through f2 S2 (525.2-550.6) before kidnap_s12_12..15 (81.7 s); kidnap_s12_01..09 have none (the "unmapped GT before" column). The s11 analogue produced the unscored wrong-pose episode in kidnap_s11_14/15 (a cross-check false alarm at the S3 entry,
   ~31 s of wrong poses before tk), which the frozen scoring did not count (it counts only after tk). Part (c) of the done-check counts the whole run for s12 and reports it without a criterion, for that reason. `lidar_hyp` / `legacy` kidnaps start 12 s before tk and do not pass through these rooms.
5. **Deep mapped-room windows (information, generator-side).** "Mapped" means only that the mapping run crossed into the room: the mapping keyframes in N1, S0, S1 end about 0.85 m inside the door, while the s12 route visits every enterable mapped room 9-10 m deep (route rule: "the hard case is kept"). Measured from the GT and the map keyframes:
   in every main-set run window except cold_s12_11 the GT is more than 1.5 m from every mapping keyframe for 4.3-22.0 s (cold) / 14.4-29.7 s (kidnap), at up to 4-9 m; all of that time is inside the mapped rooms N1, S0, S1 (none in the corridor). This is the "far from the mapping path" situation of the slow recoveries recorded in T11a (s10 floor 2, s11 cold_07, kidnap_01, kidnap_07; slow fixes, in s11_07 no wrong pose), and the region where the Fix 1 radius (1.5 m)
   and the Fix 3 radius (1.3 m) act. No main-set window contains GT in the stairwell or the elevator shaft. The planner may weigh the expected number of "slow but safe" cases accordingly; rule (b) was written for exactly that case.
6. **Not independent samples.** Same-kind trials on a floor are >= 15 s apart, except the five floor-0 kidnaps (>= 10 s, the generator's NOTE: only 4 fit at 15 s), but the recording visits each floor in ONE stay (floor 0, then 1, then 2), so the 5 cold + 5 kidnap trials of a floor come from the same stay, their windows overlap
   (cold run window 22 s, kidnap run window 40 s, against gaps of 10-30 s), and in `full` every kidnap replays the same bag from its start. All 10 floor-0 trials start within GT 48-111 s (the single floor-0 stay). kidnap_s12_07 and kidnap_s12_10 use the same GT sample as their wrong pose (floor-frame xy -4.986, 3.107; different yaw).
   The unmapped-start set is 6 trials from only 3 room visits (f1 N2, f1 N3, f2 S2; two starts per visit, 10-26 s apart, the same exit_t), and two of the three visits are one stay (N2 and N3 are 12 s apart), so its effective sample is closer to 3 or fewer; all trials come from a single recording of one building.
   A pass at 13/15 or 14/15 is a statement about this trial set, not a confidence interval.
7. **play_s of the unmapped-start trials** is converted from sim to bag seconds through the bag's /clock timing (the simulation ran slower than real time; the bag is replayed in bag time). Only the /clock topic of the s12 bag was read for this (via `prep_start.py`); the replay window covers the stay in the room plus about 20 s after the exit plus a 2 s margin.
8. **Unguarded scripts:** `run_kidnap_trials.py`, `run_unmapped_trials.py` and `run_multifloor.sh` carry no held-out guard of their own; only the driver does. Do not call them directly on `trials_s12.yaml` / `trials_unmapped_s12.yaml`.
9. **Harness checks done before the freeze (on dev data and scratch only):** the done-check block was run on a copy of the s11 outputs (above); `count_wrong_whole.py` was checked against the T11d original; `make_manifest_s12.sh` and `compare_system_s12.sh` were run into scratch / read-only (the compare script also on a scratch copy with injected faults).
   The driver itself was not run. `compare_system_s12.sh` ignores python byte-code caches (see above). The T11 safety rules also run in `lidar_hyp` (baseline); that baseline therefore is not the s10 / s11 `lidar_hyp`.

## Exact commands
Whole evaluation (the only thing to run), from the workspace root, after sign-off, with nothing else on ROS_DOMAIN_ID 91 / 92 and `VIO_PREFIX` unset:
```
HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout_s12/freeze/manifest_s12.sha256 bash data/results/phase4/heldout_s12/run_kidnap_heldout_s12.sh
```
It refuses to start without HELDOUT_RUN=1 and the canonical manifest (exit 4), when `sha256sum -c` fails (exit 4), when the s12 `SHA256SUMS` does not verify (exit 4), when `freeze/compare_system_s12.sh` fails (exit 4: the installed system differs from install_p4fix), and when another
process uses ROS_DOMAIN_ID 91/92 (exit 5; checked again before the second run). Then it runs (i) the main set
```
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID -u VIO_PREFIX -u VIO -u PHASE3 bash -c \
  'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 src/storeyloc_localization/scripts/run_kidnap_trials.py \
   data/results/phase4/heldout_s12/kidnap/trials_s12.yaml data/results/phase4/heldout_s12/kidnap --modes full,lidar_hyp,legacy --domains 91,92'
```
(the UNCHANGED frozen runner; at most two replays at a time, one per domain; per trial it executes `run_multifloor.sh <s12 dir> data/maps/p3_s06b <out> <initial floor> <mode args>` with
full: `reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true visual_db:=data/maps/p3_s06b_visual`; lidar_hyp: `reloc_hypotheses:=true use_camera_reloc:=false
camera_crosscheck:=false reloc_odom_topic:=none`; legacy: `PHASE3=1 use_camera_reloc:=false reloc_odom_topic:=none`; cold trials `COLD=1 START_SIM_AT=<t0> play_duration:=22`; kidnap trials
`START_SIM_AT=<tk-12>` (full: `0.0`) with `kidnap_t kidnap_floor kidnap_x kidnap_y kidnap_z kidnap_yaw play_duration` from the trial; each trial writes cmd.txt with the exact command), then (ii) the unmapped-start set
```
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID -u VIO_PREFIX -u VIO -u PHASE3 bash -c \
  'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 data/results/phase4/heldout_s12/kidnap/run_unmapped_trials.py \
   data/results/phase4/heldout_s12/kidnap/trials_unmapped_s12.yaml data/results/phase4/heldout_s12/kidnap/unmapped --modes full,lidar_hyp --domains 91,92'
```
(the same arguments as the main runner's cold trials, `COLD=1 START_SIM_AT=<t0> play_duration:=<play_s>` with play_s in bag seconds from the trial), then the scoring
```
python3 src/storeyloc_localization/scripts/eval_kidnap.py data/results/phase4/heldout_s12/kidnap/trials_s12.yaml data/results/phase4/heldout_s12/kidnap --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor
python3 data/results/phase4/heldout_s12/kidnap/eval_unmapped.py data/results/phase4/heldout_s12/kidnap/trials_unmapped_s12.yaml data/results/phase4/heldout_s12/kidnap/unmapped --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor
```
and the done-check ((a), (b), (c) in `kidnap/done_check.txt`). Wall time estimate about 1.5 h for 87 replays (extrapolated from the s11 run, 87 replays 07:59-09:28; the s12 full kidnaps with tk up to 612 s replay from the bag start, up to about 12 min each); not measured on s12.
Resume: a (mode, trial) with a DONE marker is skipped; a directory without DONE is moved to `<dir>.partial.<time>` (never overwritten or deleted). Outputs: `data/results/phase4/heldout_s12/kidnap/{full,lidar_hyp,legacy}/<trial id>/`,
`.../kidnap/unmapped/{full,lidar_hyp}/<trial id>/`, `kidnap/results.json`, `kidnap/summary.md` (table first), `kidnap/eval.out`, `kidnap/unmapped/results_unmapped.json`, `kidnap/unmapped/summary_unmapped.md` (table first),
`kidnap/unmapped/eval.out`, `kidnap/done_check.txt`, `kidnap/driver.log`. (`eval_kidnap.py` treats every sub-directory of `kidnap/` as a mode; the `unmapped/` sub-directory holds no main-set trial ids and is skipped, as in s11.)

## Re-run policy
Re-runs only for an infrastructure failure (crash, no data, DDS / domain collision), documented with log evidence in `data/results/phase4/heldout_s12/kidnap/RERUNS.md`; never because of a result. A (mode, trial) that completed and produced poses is not repeated.

## Planner sign-off

Signed 2026-11-26 23:16 IST by the planner (main session).
- **Manifest:** `freeze/manifest_s12.sha256`, 2997 entries, sha256 `8511981f18b108bc7db2c192acbb5b2903ddca87f62d8ccf5991b85893d07547`.
  It equals the T11f-prep checker's scratch run, so nothing listed changed between that review and the sign-off.
- **System:** `install/` is byte-identical to `install_p4fix/` (compare_system_s12.sh: PASS 1308 / FAIL 0; one extra `__pycache__` file is ignored).
  floor_coordinator_node sha256 `48f6bec1404869721884996cce4de2e86882498c1dd42d9e6efe5f336c31af15`.
- **Reviews passed before signing:**
  - T11a design + follow-up (checker PASS twice).
  - T11c integration (PASS 10/10).
  - T11d implementation (PASS, no bugs).
  - T11e dev validation (PASS, 8/8 checks):
    - D1 max exposure after detection 2.29 s with 0 false accepts.
    - D2 unmapped 0/6.
    - D3 full s10 12/12 and s11 14/13, unchanged.
    - D4 s04/s05/s09 bit-identical; s11 tracking ATE 0.681 -> 0.059 m.
    - D6 0 pre-tk wrong poses.
  - T11f-prep (PASS 8/8; the s12 trials were regenerated identically by the checker).
- **Additional disclosures from T11e (dev data):**
  - The only verdict change was lidar_hyp cold_s11_09, SUCCESS -> FAIL. Fix 2 deferred a correct marginal accept; it fixed at 15.7 s with 0 wrong poses.
    Full mode was unchanged. Expect similar "slow but safe" deferrals in lidar_hyp on s12.
  - Fix 3 made kidnap_s11_12 (full) detect later, 2.53 s vs 1.60 s, with recovery 3.8 s vs 2.3 s. It is still SUCCESS.
- **Done-check:** fixed as written above, parts (a) the first-planned rule, (b) the owner's acceptance rule, (c) whole-run counts reported.
  The planner will judge the run by the driver's printed verdicts only.
- **Run:** once, by the planner, with `HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout_s12/freeze/manifest_s12.sha256 bash data/results/phase4/heldout_s12/run_kidnap_heldout_s12.sh`.
  Re-runs are allowed only for documented infrastructure failures (RERUNS.md). Nothing is tuned on s12.
