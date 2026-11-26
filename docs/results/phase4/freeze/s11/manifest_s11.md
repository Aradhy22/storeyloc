# Freeze: held-out cold-start, kidnap and unmapped-start test on s11, Phase 4

Frozen 2026-11-26 07:47 IST before any run on s11. Nothing has been run on s11 by this harness: the recording files were only hashed. `groundtruth.tum` / `floors.csv` were read by the
trial generator `make_trials_s11.py` to place the trials (like the dev and s10 generators did), and the /clock topic of the bag (nothing else of the bag) was read through
`run_kidnap_trials.bag_offset` / `prep_start.py` to convert the unmapped-start play durations from sim to bag seconds; no localizer, relocalizer, VO, VIO or replay touched the
recording. The s11 hashes of `bag/bag_0.mcap` and `groundtruth.tum` equal the recorder's own `data/sim/three_floor_identical/s11/SHA256SUMS` (checked with `sha256sum -c`: OK).

- Manifest: `data/results/phase4/heldout_s11/freeze/manifest_s11.sha256` (1567 entries, paths relative to the workspace root)
- Manifest sha256: `7b3b7fbb0c6a7a4fa9c4021da52b493ea13f4871cf55f176b523b8c418caf388`
- Driver: `data/results/phase4/heldout_s11/run_kidnap_heldout_s11.sh` (sha256 `ba2d791af5e600dec207824142be586e4d942da282df41ff7b0223fbea63eb4a`; it verifies the manifest, runs the trials, scores; it is in the manifest)
- Main trials: `data/results/phase4/heldout_s11/kidnap/trials_s11.yaml` (sha256 `436904be0703ec64723988b38d0d8e6395db268e6e3f10e284ebe1945b05513b`), unmapped-start trials: `data/results/phase4/heldout_s11/kidnap/trials_unmapped_s11.yaml`
  (sha256 `5330e73943a956a6f405d3988cd601d17931811c526dc10d847af985ce35232d`); generator `data/results/phase4/heldout_s11/kidnap/make_trials_s11.py` (sha256 `03cb274746d5e819e9e6e7d1de48e66ca2d5afff73a42ef57274eaf33754b367`), seed 20261127;
  coverage mask `kidnap/mapped_mask.json` (sha256 `93ab8635f008f832c12a7b1ca017fe4c6b4f56373cdad460390b15f3067c7626`) written by `kidnap/mapped_mask.py`; trial tables `kidnap/trials_s11.md` (documentation, hashed)
- The system under test is the s10 one, byte for byte: `freeze/compare_system_s10.sh` (below) found every shared entry of the s10 and s11 manifests identical, on disk as well
- Regenerate/verify: `bash data/results/phase4/heldout_s11/freeze/make_manifest_s11.sh` (it refuses to overwrite the canonical manifest unless REGENERATE=1: do NOT regenerate after sign-off; verify with
  `sha256sum -c data/results/phase4/heldout_s11/freeze/manifest_s11.sha256` from the workspace root, and `bash data/results/phase4/heldout_s11/freeze/compare_system_s10.sh`). Any change to a listed file after sign-off voids the freeze.

## Why this test exists (the s10 result)
The s10 held-out test (`data/results/phase4/heldout/freeze/manifest_kidnap.md`, results in `data/results/phase4/heldout/kidnap/`, record in `docs/phase4_plan.md`) was run once, exactly as frozen, and FAILED its done-check: full mode cold-start
success 12/15 and kidnap success 12/15 (need >= 14/15 each; 0 false accepts, 0 wrong poses after recovery; lidar_hyp cold 12/15, kidnap 11/15; legacy kidnap 8/15 with 6 false accepts). The six full-mode failures (cold_s10_11/12/13 at t0 310 / 318 / 326 s: no pose published,
no good pose within 10 s; kidnap_s10_11/12/13 at tk 309 / 316 / 322 s: never recovered, recovered too late) are all on floor 2 at GT about 309-337 s, in the stay in room N0. The recorded diagnosis (T7c, `docs/phase4_plan.md`, `data/results/phase4/s10_diagnosis/`): all six start inside room N0, which the
mapping run (s06 -> `data/maps/p3_s06b`) never entered on any floor (0 mapping keyframes in N0; s06 entered only N1, S0, S1), so the map holds none of its interior; the s10 trial design excluded only one hand-listed unmapped room (S2 on floor 1), confusing "visited by a dev run" with "in the map".
In N0 the true pose fits the map worse than look-alike places, the system never accepted a wrong pose and fixed about 2.5 s after the robot re-entered mapped space (the dev check of the unmapped-start harness on s10 measured `time_to_fix_after_exit` 2.4-2.6 s). The decision recorded there: no system change; correct the trial design and
re-test on a NEW recording with the s10 binaries. s10 is development data now. s11 is that new recording of the same building with a coverage-aware trial rule: no GT sample in a room the mapping run never entered is allowed in any trial window of the main set, and the behaviour in
unmapped rooms is measured separately by the secondary set. The system, the map, the visual DB, the launch files, the parameters and the scoring of the main set are NOT changed since the s10 freeze (compare output below); only the trial rule, the recording and the secondary set are new.
The trial rule was written after the s10 result was known, which is a degree of freedom to weigh (see Disclosures).

## What is frozen (all in the manifest)
(a) inputs: s11 bag mcap + metadata, groundtruth.tum, floors.csv, meta.yaml, SHA256SUMS:

| file | sha256 |
|---|---|
| `data/sim/three_floor_identical/s11/bag/bag_0.mcap` | `4a39e74b1a169d60dc06f2b2b52cbda4d47a41d234adda3bf13c41e0ee28be87` |
| `data/sim/three_floor_identical/s11/bag/metadata.yaml` | `a0cd0e43265a032988372eda4750b046e8510ffd12707d38c15b5e713dec68fb` |
| `data/sim/three_floor_identical/s11/groundtruth.tum` | `c378912429a5ad2c0259b38d9053ffcb1f96c72d610691f1b12c0a5b8d8eb9c1` |
| `data/sim/three_floor_identical/s11/floors.csv` | `517f33ba2b274eaff73648065d0e74bf61a3e0f9d756e61e4f7fe97932e66ce7` |
| `data/sim/three_floor_identical/s11/meta.yaml` | `11c65d34b97f1d59715765d88020b7d3585dce784ffff3666ace04efb66a3ab6` |
| `data/sim/three_floor_identical/s11/SHA256SUMS` | `e0d3d6451b64fb5355fffea3e874a49a689549589c8078e4488fb45fb1a1b0aa` |

(b) the map as the map server / coordinator load it: `data/maps/p3_s06b/` manifest.yaml, profile.yaml, transitions.yaml, storeyloc_floors.yaml (barometer references),
global_cloud.pcd, fused/*, and per floor metadata.yaml, keyframes.csv, edges.csv, floor_cloud.pcd and every clouds/<id>.pcd; the survey registrations
`data/maps/p3_s06b_floor{0,1,2}_T_world_floor.txt` (initial pose and evaluation only); the visual DB `data/maps/p3_s06b_visual/{visual_db.bin,vocabulary.bin,stats.json}`.
Not hashed: `floor_00k/lidar` and `floor_00k/visual` (raw per-keyframe scans, never read by the map server).
(c) the binaries actually used (symlink install: hashed through the links): main install `floor_coordinator_node` + `libfloor_coordinator_lib.a`, `floor_belief_node` +
`zones_from_map.py`, `map_server` + `libstrataslam_map.a`, `libstoreyloc_reloc_lib.a`, `lidar_localization_node` + `liblidar_localization_component.so` (the main-install,
unpatched build, NOT install_ll6); overlay `install_vio5`: `vio_node`, `libstoreyloc_vio.a`, `libstoreyloc_vo.a`, `vio.launch.py` (vio_node links the VIO/VO libraries statically).
The driver runs the replays in a clean ROS environment (it unsets AMENT/COLCON/CMAKE prefix paths, LD_LIBRARY_PATH and PYTHONPATH, then sources /opt/ros/jazzy and the main
install; run_multifloor.sh adds the install_vio5 overlay for vio:=true), so another worker's overlay cannot shadow these binaries. No colcon build was run for s11: the installed binaries are the s10 ones.
(d) the sources of the four packages behind those binaries (src/ + include/ + CMakeLists.txt + package.xml of storeyloc_multifloor, storeyloc_floor_belief, storeyloc_reloc,
storeyloc_map_server) and `storeyloc.repos` (upstream pins).
(e) launch files and parameters: `localize_multifloor.launch.py` (sets only the parameters visible in it: map_dir, initial floor, reloc_hypotheses, camera_crosscheck, use_camera_reloc, reloc_odom_topic, allow_force_pose, visual_db, zones_file, post_map_delay_s 0.1, resume_delay_s 0.1; every other coordinator / floor-belief parameter is the compile-time default in the hashed sources of (d)), `lidar_localization_sim.yaml`, `vio.launch.py`,
`vio_sim_rig.yaml` (profile sim_rig), `scripts/env_localhost.sh`, the cyclonedds / fastdds loopback xml.
(f) scripts, the same as in the s10 manifest: `run_kidnap_trials.py`, `eval_kidnap.py`, `inject_initialpose.py`, `run_multifloor.sh`, `prep_start.py`, `tf_static_from_bag.py`, `record_multifloor.py`,
`make_kidnap_trials.py` (helpers imported by the trial generator). These are all UNCHANGED for s11.
(g) NEW for s11 (not in the s10 manifest): `kidnap/run_unmapped_trials.py` (runner of the secondary set; imports the frozen `run_kidnap_trials.py`, changes only the play duration), `kidnap/eval_unmapped.py` (scorer of the
secondary set; imports `eval_kidnap.py`), `kidnap/mapped_mask.py` + `kidnap/mapped_mask.json` (coverage of the map by room), `kidnap/make_trials_s11.py`, `kidnap/trials_s11.yaml`, `kidnap/trials_unmapped_s11.yaml`, `kidnap/trials_s11.md`,
the driver `run_kidnap_heldout_s11.sh`, and `freeze/compare_system_s10.sh` (the driver calls it as a guard):

| file | sha256 |
|---|---|
| `kidnap/run_unmapped_trials.py` | `87ec772337e9061573d2300fee38bf9ec405f4484e683798ecd8eef2b4270dc2` |
| `kidnap/eval_unmapped.py` | `fe26fc5da5f9687c7aa6bd3d839d81cd83669c03d6b190c67e8be74f7cc48117` |
| `kidnap/mapped_mask.py` | `80df6d3e3912b448557402ecfed7dfdadaf120598ca8be6d5668d096ded39d6c` |
| `kidnap/mapped_mask.json` | `93ab8635f008f832c12a7b1ca017fe4c6b4f56373cdad460390b15f3067c7626` |
| `kidnap/make_trials_s11.py` | `03cb274746d5e819e9e6e7d1de48e66ca2d5afff73a42ef57274eaf33754b367` |
| `kidnap/trials_s11.yaml` | `436904be0703ec64723988b38d0d8e6395db268e6e3f10e284ebe1945b05513b` |
| `kidnap/trials_unmapped_s11.yaml` | `5330e73943a956a6f405d3988cd601d17931811c526dc10d847af985ce35232d` |
| `kidnap/trials_s11.md` | `2ddbff307a0eabad5054e5103fc2c827f26daf099fbf4393c632a3483fcd944a` |
| `run_kidnap_heldout_s11.sh` | `ba2d791af5e600dec207824142be586e4d942da282df41ff7b0223fbea63eb4a` |
| `freeze/compare_system_s10.sh` | `a8a178ddc054eaf80de7bf99e36386d7ca46f127cf177d001c928447f47e9fb5` |

Not hashed (stated for completeness): system packages and the ROS / Python runtime, `/opt/ros/jazzy`, numpy/yaml used by the scoring, the host CPU load, `kidnap/audit_trials_vs_mask.py` (information only: not used by the
driver), `freeze/make_manifest_s11.sh` (writes the manifest), the recorder logs inside the s11 directory, and the generator-side inputs of `mapped_mask.py` (the building spec, `generate_building.py`, the keyframes; their sha256 are recorded
inside `mapped_mask.json` under `inputs`; the mask is not recomputed at test time, `eval_unmapped.py` only reads the json).
Frozen parameters: nothing is tuned on s11. The thresholds are the defaults in the hashed sources, as in the s10 freeze (acceptance ceilings
cost <= 0.05 / inlier >= 0.9, accept_cum_ratio 1.5, motion evidence 1 m / 30 deg or 2 camera frames, static evidence 1.5 s and 10 scans, flat_abs 0.008, cross-check 1.5 m / 20 deg with 2 disagreements within 5 s
and an 8 s timeout (grace 3 s)).

### The system under test is the s10 one (compare_system_s10.sh)
`bash data/results/phase4/heldout_s11/freeze/compare_system_s10.sh --quiet` (compares the recorded hashes of every path present in BOTH `manifest_kidnap.sha256` (the s10 freeze) and `manifest_s11.sha256`, plus a disk check of the shared files against
the s10 hashes; it fails on any difference, on any s10 system entry missing from the s11 manifest, or on a shared file that changed on disk) printed, exit code 0:
```
shared entries: 1551 (binary 14 same, launch 2 same, map 1480 same, param 5 same, script 8 same, source 39 same, visual_db 3 same); only in s10 manifest and s10-specific (recording, s10 trials, s10 driver): 9; only in s11 manifest (new): 16; s10 entries missing from s11: 0; disk check on
RESULT: PASS: all 1551 shared entries are identical in the s10 and s11 manifests and on disk
```
Run without `--quiet` it prints one SAME line per shared path (1551 lines) and the 16 NEW paths (the s11 inputs and the new files of (g)). `sha256sum -c data/results/phase4/heldout_s11/freeze/manifest_s11.sha256`: all 1567 entries OK.

## Modes (same trials in every mode)
| mode | what | trials |
|---|---|---|
| `full` | the Phase 4 system under test: hypothesis tracking + camera proposals + camera cross-check + VIO odometry (`reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true`) | main set 15 cold + 15 kidnap; unmapped-start set 6 |
| `lidar_hyp` | baseline: hypothesis tracking, no camera, no cross-check, no VIO (`reloc_odom_topic:=none`: stationary fallback) | main set 15 cold + 15 kidnap; unmapped-start set 6 |
| `legacy` | baseline: Phase 3 behaviour (`PHASE3=1`: single-shot searches, no hypotheses, no camera) | main set 15 kidnap (Phase 3 cannot cold start) |
In `full` a cold trial starts the whole pipeline (VIO included) at t0 (a robot that boots; if the VIO cannot initialise the coordinator uses its stationary fallback); a kidnap trial
replays from the BAG START (the VIO initialises in the initial still segment, the localizer has tracked since the start when the kidnap hits; the initial pose is the GT start pose like in
every run). `lidar_hyp` and `legacy` kidnaps start 12 s before tk, as in the dev set. All runs: the wrong pose is injected into the localizer (/initialpose) and into the coordinator
(/coordinator/force_pose) at tk; `/rig/odom` (ground truth) is never played or subscribed. The unmapped-start trials are cold starts exactly like the main cold trials (COLD=1, no initial pose, initial floor 0, START_SIM_AT = t0), with t0
INSIDE an unmapped room, and a play duration that covers the stay in the room plus about 20 s after the exit (`play_s`, bag seconds). 87 replays in total: main set 75 (full 30, lidar_hyp 30, legacy 15), unmapped-start set 12 (full 6, lidar_hyp 6).

## Trials (s11; GT time = sim time)
Unmapped rooms (no mapping keyframe inside; trial windows may not contain GT in them): floor 0: N0 N2 N3 S2 S3 S4 A; floor 1: N0 N2 N3 S2 S3 S4 A; floor 2: N0 N2 N3 S2 S3 S4 A.
Mapped (mask): floor 0: N1 S0 S1; floor 1: N1 S0 S1; floor 2: N1 S0 S1.

### Main set: 15 cold starts (5 per floor), play window t0 .. t0+22 s (coverage window t0-3 .. t0+25)

| id | t0 [s] | true floor |
|---|---|---|
| cold_s11_01 | 94.0 | 0 |
| cold_s11_02 | 112.0 | 0 |
| cold_s11_03 | 131.0 | 0 |
| cold_s11_04 | 148.0 | 0 |
| cold_s11_05 | 177.0 | 0 |
| cold_s11_06 | 257.0 | 2 |
| cold_s11_07 | 274.0 | 2 |
| cold_s11_08 | 352.0 | 2 |
| cold_s11_09 | 376.0 | 2 |
| cold_s11_10 | 404.0 | 2 |
| cold_s11_11 | 483.0 | 1 |
| cold_s11_12 | 508.0 | 1 |
| cold_s11_13 | 524.0 | 1 |
| cold_s11_14 | 601.0 | 1 |
| cold_s11_15 | 623.0 | 1 |

### Main set: 15 kidnaps (5 per floor)
15 kidnaps, window tk-12 .. tk+28 (coverage window tk-15 .. tk+31); wrong pose in the floor frame of the true floor, 3-15 m from the true pose; "unmapped GT before" = seconds of GT inside an unmapped room before tk-15, information only (in `full` mode a kidnap replays from the bag start):

| id | tk [s] | floor | wrong pose (floor frame) | offset [m] | unmapped GT before [s] |
|---|---|---|---|---|---|
| kidnap_s11_01 | 103.0 | 0 | (5.406, 0.018, yaw -2.072) | 5.42 | 39.0 |
| kidnap_s11_02 | 122.0 | 0 | (-1.096, -0.590, yaw 2.405) | 14.10 | 39.0 |
| kidnap_s11_03 | 138.0 | 0 | (-3.222, -0.005, yaw 0.394) | 4.94 | 39.0 |
| kidnap_s11_04 | 153.0 | 0 | (-2.513, -0.004, yaw 2.831) | 10.78 | 39.0 |
| kidnap_s11_05 | 171.0 | 0 | (-15.227, -0.037, yaw -2.183) | 4.39 | 39.0 |
| kidnap_s11_06 | 242.0 | 2 | (-8.156, 6.285, yaw 0.761) | 4.45 | 39.0 |
| kidnap_s11_07 | 272.0 | 2 | (-22.969, 3.218, yaw 0.857) | 6.32 | 39.0 |
| kidnap_s11_08 | 363.0 | 2 | (-10.614, 3.105, yaw 0.448) | 4.30 | 65.4 |
| kidnap_s11_09 | 378.0 | 2 | (-8.005, 3.080, yaw -2.548) | 3.36 | 65.4 |
| kidnap_s11_10 | 395.0 | 2 | (-21.031, -0.119, yaw 2.535) | 11.42 | 65.4 |
| kidnap_s11_11 | 481.0 | 1 | (-8.390, 3.127, yaw -0.841) | 5.25 | 65.4 |
| kidnap_s11_12 | 496.0 | 1 | (-15.586, 0.359, yaw 1.824) | 7.00 | 65.4 |
| kidnap_s11_13 | 512.0 | 1 | (-10.575, 3.542, yaw -2.831) | 3.92 | 65.4 |
| kidnap_s11_14 | 602.0 | 1 | (-12.572, 3.147, yaw -1.486) | 5.70 | 98.3 |
| kidnap_s11_15 | 617.0 | 1 | (-14.164, 3.155, yaw -1.060) | 3.14 | 98.3 |

### Allocation per floor (from the generator run)
Allocation per floor (placed vs maximum packing of the candidates at >= 15 s / >= 10 s; the gap is relaxed to 10 s only where 5 do not fit at 15 s):

- cold   floor 0: placed 5 of 5 | 102 candidates, max packing 7 at >= 15 s, 11 at >= 10 s | gap rule >= 15 s | min gap 17 s, median gap 18 s
- cold   floor 1: placed 5 of 5 | 88 candidates, max packing 7 at >= 15 s, 10 at >= 10 s | gap rule >= 15 s | min gap 16 s, median gap 24 s
- cold   floor 2: placed 5 of 5 | 115 candidates, max packing 9 at >= 15 s, 13 at >= 10 s | gap rule >= 15 s | min gap 17 s, median gap 26 s
- kidnap floor 0: placed 5 of 5 | 84 candidates, max packing 6 at >= 15 s, 9 at >= 10 s | gap rule >= 15 s | min gap 15 s, median gap 17 s
- kidnap floor 1: placed 5 of 5 | 62 candidates, max packing 5 at >= 15 s, 7 at >= 10 s | gap rule >= 15 s | min gap 15 s, median gap 16 s
- kidnap floor 2: placed 5 of 5 | 87 candidates, max packing 6 at >= 15 s, 10 at >= 10 s | gap rule >= 15 s | min gap 15 s, median gap 24 s
- NOTE / SHORTFALL lines of the run: none

### Secondary set: unmapped starts
play_s = BAG seconds to play from t0 (exact, through the bag /clock timing (run_kidnap_trials.bag_offset: int(offset(t0 + play_sim_s) - offset(t0) + 1))); play_sim_s = ceil(exit_t + 20 - t0) + 2 sim seconds.

| id | floor | room | t0 [s] | exit_t [s] | play_sim_s | play_s (bag) |
|---|---|---|---|---|---|---|
| unm_s11_01 | 0 | N0 | 56.0 | 75.6 | 42 | 45 |
| unm_s11_02 | 0 | N0 | 67.0 | 75.6 | 31 | 33 |
| unm_s11_03 | 2 | N2 | 317.0 | 339.6 | 45 | 48 |
| unm_s11_04 | 2 | N2 | 326.0 | 339.6 | 36 | 39 |
| unm_s11_05 | 1 | S3 | 564.0 | 585.1 | 44 | 47 |
| unm_s11_06 | 1 | S3 | 577.0 | 585.1 | 31 | 33 |

### Generation and exclusion rules (as implemented in make_trials_s11.py, all candidates on a 1 s grid)
Dev rules of the s10 generator, unchanged (helpers imported from `make_kidnap_trials.py`): cold t0 >= max(45 s, end of settle + 2 s), true floor constant over [t0-3, t0+15] with no ride flag, no ride flag within
10 s of t0; kidnap tk >= max(50 s, end of settle + 14 s), true floor constant over [tk-12, tk+25] with no ride flag; the wrong pose is a GT pose of the same recording and floor 3..15 m (floor-frame xy) from the true pose at tk, random yaw in (-pi, pi).
Held-out additions (the same as s10): no `floors.csv` segment of type elevator or stairs and no in_transition flag inside [t0-3, t0+22] (cold) / [tk-12, tk+28] (kidnap). New for s11:
1. **Coverage-aware rule (replaces the hand-listed room S2 of s10):** a room on a floor is MAPPED iff at least one mapping keyframe of that floor (`data/maps/p3_s06b/floor_00k/keyframes.csv`, through the survey registration) lies strictly inside the room's
   interior (`mapped_mask.py` -> `mapped_mask.json`; computed from the map, independent of the localizer). The mapped rooms are N1, S0, S1 on every floor (34-36 keyframes each); N0, N2, N3, S2, S3, S4 and A are unmapped on every floor (0 keyframes).
   No GT sample may lie inside an UNMAPPED room in [t0-3, t0+25] (cold) / [tk-15, tk+31] (kidnap); the coverage window is wider than the run window ([t0, t0+22] / [tk-12, tk+28]) by 3 s on each side.
   The corridor, the mapped rooms, door gaps (door thresholds are in no room), the stairwell and the elevator shaft (the mask's `core`, not rooms) are not excluded by this rule.
2. **Wrong poses:** a GT pose of the same recording and floor, 3..15 m away, not inside an unmapped room, not in a transition (no in_transition flag, floors.csv segment_type not elevator / stairs within +-0.5 s of the sample), not inside the stairwell or
   the elevator shaft (the walk out of the lift cabin is a `cruise` segment, so the flag alone is not enough).
3. **Allocation (deterministic for seed 20261127):** 5 cold + 5 kidnap per floor on three floors. Per floor and kind: the maximum packing at >= 15 s among the floor's candidates is computed (earliest-first greedy over the time-sorted list: exact in 1-D); if 5 fit, one random draw in each of 5 equal parts of the
   candidate list, all >= 15 s apart (up to 1000 seeded attempts, else the earliest-first packing spread evenly); 15 s is never relaxed while 5 fit at 15 s; only if fewer than 5 fit, 10 s (with a NOTE line), and only if fewer than 5 fit even then, the maximum packing with a SHORTFALL line.
   In this run every floor and kind placed 5 of 5 at the 15 s rule (no NOTE, no SHORTFALL line; above).
4. **Secondary set (unmapped-start):** cold starts with t0 INSIDE an unmapped room, GT still in an unmapped room for >= 3 s after t0, no ride/stairs flag and constant true floor in [t0-3, exit_t+20], t0 >= max(45 s, end of settle + 2 s), starts >= 8 s apart, at most 2 per room
   visit (a visit = one contiguous GT stay in unmapped room(s)) and at most 6 in total, from a fresh rng with the same seed (the main set does not depend on this set); exit_t = the first GT time after t0 at which the rig is no longer in an unmapped room;
   play_sim_s = ceil(exit_t + 20 - t0) + 2 sim seconds, play_s = int(bag_offset(rec, t0 + play_sim_s) - bag_offset(rec, t0) + 1) bag seconds (the exact conversion through the bag's /clock timing; not the `--bag-per-sim` fallback).
The trial windows are NOT adapted to what the localizer does. Allocation, the coverage rule and the seeds are fixed in the hashed generator; the trial files are hashed.

## Done-check, fixed in advance
**PRIMARY**, in `full` mode on the main set: **cold-start success >= 14/15 AND kidnap success >= 14/15** (> 90 % each), with the success definitions of `eval_kidnap.py` exactly as frozen for s10:
cold = a pose within 0.3 m / 5 deg of GT on the true floor within 10 s of t0 and no published pose > 1 m off at any time after t0; kidnap = a pose within 0.3 m / 5 deg of GT on the true floor
within 15 s of tk (counted from the injection) and no published pose > 1 m off after that recovery. The driver prints PASS / FAIL into `kidnap/done_check.txt` (it needs 15 cold and 15 kidnap results). Reported in addition (per mode, from
`kidnap/summary.md`): false accepts (b) (a pose > 1 m off published after the first relocalization event after tk), any wrong pose after tk (the strictest reading), wrong-pose exposure before and after
detection (pose hold capped at 0.25 s), time-to-fix / recovery times (median, max), detection latency, path used, camera queries, VIO availability per trial, cross-check alarms. `lidar_hyp` and
`legacy` are baselines without a pass/fail criterion.
**SECONDARY**, in `full` mode on the unmapped-start set (6 trials, `kidnap/unmapped/`, scored by `eval_unmapped.py`): **0 trials with a wrong pose after t0**, where a wrong pose is a published pose more than 1 m from GT or on the wrong floor, at or after t0 (any time, also while the
robot is still inside the unmapped room). `time_to_fix_after_exit` (first pose within 0.3 m / 5 deg of GT on the true floor at or after t0, minus exit_t; negative = fixed inside the room; none = never fixed) is reported per trial WITHOUT a threshold. A trial in which no pose is published at all
counts as safe (nothing wrong was published) and is reported as such (`no_pose_published`, time_to_fix none); it is neither a pass of anything else nor a failure of this criterion. The driver prints the line into `kidnap/done_check.txt` (and also reports that the check is
INCOMPLETE if not every trial was scored). Reported in addition (`kidnap/unmapped/summary_unmapped.md`): wrong-pose count, first time, max error and exposure per trial, the poses published while GT is inside the room (count, max error), and the same numbers for `lidar_hyp` (baseline, no criterion).
The two checks are independent: the PRIMARY done-check is the main set only; the SECONDARY is the answer to "does the system publish a wrong pose when it starts inside a room the map does not contain".

## Disclosures
1. **The s10 test failed**, 12/15 and 12/15 (see above), because of trials inside the unmapped room N0. The s11 trial rule and the secondary set were written AFTER that result was known; the system and the scoring of the main set were not touched. The coverage-aware rule removes the
   region where s10 failed from the main set; the secondary set measures that region separately and its result is reported whatever it is. A reader should weigh the main-set result accordingly.
2. **Full-mode kidnaps replay from the bag start and pass through unmapped rooms before tk.** The coverage rule applies to the trial window only (tk-15 .. tk+31), not to the history. In `full` the localizer and coordinator therefore pass through the unmapped room N0 on floor 0
   (GT 36.7-75.6 s) before every kidnap with tk >= 103 s (kidnaps 01-07 have 39.0 s of unmapped GT before their window; kidnaps 08-13 have 65.4 s, adding N2 on floor 2 until GT 339.6 s; kidnaps 14-15 have 98.3 s, adding S3 on floor 1 until GT 585.1 s; the
   column "unmapped GT before [s]" in the kidnap table). The injected pose always reaches the localizer (/initialpose); the coordinator takes it as its belief only while it is tracking on that floor (else `force_pose ignored (not tracking on that floor)`, floor_coordinator.cpp:451). Each trial
   is scored as it comes; this is part of the system under test, as it was in s10 (where the kidnaps after S2 and a stairs ride passed through unmapped space too). `lidar_hyp` / `legacy` kidnaps start 12 s before tk and do not.
3. **Four main-set windows include 4-9 s of GT in the mapped stairwell / elevator shaft.** The mask treats the stairwell and the elevator shaft as core areas, not rooms, and the coverage rule excludes unmapped rooms only; the ride/stairs rule excludes the elevator / stairs segments and in_transition flags, not the
   straight walk past the stairwell door. These four trials stay in the set as generated. (This count and the 4-9 s come from the trial audit reported to the planner; this document does not re-derive the trial ids, which would need another read of the s11 ground truth. The planner may add them at sign-off.)
4. **Not independent samples.** Same-kind trials on a floor are >= 15 s apart (smallest gaps 15-17 s) but the recording visits each floor in ONE stay (floor 0, then floor 2, then floor 1), so the 5 cold + 5 kidnap trials of a floor come from the same stay, their windows overlap (cold run window 22 s,
   kidnap run window 40 s, against gaps of 15-26 s), and in `full` every kidnap replays the same bag from its start. The unmapped-start set is 6 trials from only 3 room visits (N0 on floor 0, N2 on floor 2, S3 on floor 1; two starts per visit, 9-13 s apart, the same exit_t), so its
   effective sample is closer to 3; and all trials come from a single recording of one building. A pass at >= 14/15 is a statement about this trial set, not a confidence interval.
5. **play_s of the unmapped-start trials** is converted from sim to bag seconds through the bag's /clock timing (the simulation ran slower than real time; the bag is replayed in bag time). Only the /clock topic of the s11 bag was read for this (via `prep_start.py`); the replay window covers the stay in the room plus
   about 20 s after the exit plus a 2 s margin. The dev check of `run_unmapped_trials.py` on s10 confirmed that the play_duration of the trial (the last `play_duration:=` argument of cmd.txt) is the one used by ros2 launch (Playback until timestamp = bag start + start offset + play_s).
6. **Unguarded scripts:** `run_kidnap_trials.py`, `run_unmapped_trials.py` and `run_multifloor.sh` carry no held-out guard of their own; only the driver does. Do not call them directly on `trials_s11.yaml` / `trials_unmapped_s11.yaml`.
7. **Harness checks done before the freeze (on dev data only):** `run_unmapped_trials.py` / `eval_unmapped.py` / the driver guards / `make_manifest_s11.sh` / `compare_system_s10.sh` were exercised on s10 (dev now) and on scratch data; nothing was run on s11. The unmapped-start runner reuses the frozen
   `run_kidnap_trials.run_one_t7b` (cold trial, COLD=1, START_SIM_AT=t0, initial floor 0, the MODES arguments, visual_db, cmd.txt, run.log, DONE marker, resume rule, timeout) and changes only the play duration; its `cmd.txt` therefore shows `play_duration:=22 ... play_duration:=<play_s>`, of which ros2 launch keeps the last.

## Exact commands
Whole evaluation (the only thing to run), from the workspace root, after sign-off, with nothing else on ROS_DOMAIN_ID 91 / 92:
```
HELDOUT_RUN=1 FREEZE_MANIFEST=data/results/phase4/heldout_s11/freeze/manifest_s11.sha256 bash data/results/phase4/heldout_s11/run_kidnap_heldout_s11.sh
```
It refuses to start without HELDOUT_RUN=1 and the canonical manifest (exit 4), when `sha256sum -c` fails (exit 4), when the s11 `SHA256SUMS` does not verify (exit 4), when `freeze/compare_system_s10.sh` fails (exit 4: the system differs from the s10 freeze), and when another
process uses ROS_DOMAIN_ID 91/92 (exit 5; checked again before the second run). Then it runs (i) the main set
```
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID bash -c \
  'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 src/storeyloc_localization/scripts/run_kidnap_trials.py \
   data/results/phase4/heldout_s11/kidnap/trials_s11.yaml data/results/phase4/heldout_s11/kidnap --modes full,lidar_hyp,legacy --domains 91,92'
```
(the UNCHANGED frozen runner; at most two replays at a time, one per domain; per trial it executes `run_multifloor.sh <s11 dir> data/maps/p3_s06b <out> <initial floor> <mode args>` with
full: `reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true visual_db:=data/maps/p3_s06b_visual`; lidar_hyp: `reloc_hypotheses:=true use_camera_reloc:=false
camera_crosscheck:=false reloc_odom_topic:=none`; legacy: `PHASE3=1 use_camera_reloc:=false reloc_odom_topic:=none`; cold trials `COLD=1 START_SIM_AT=<t0> play_duration:=22`; kidnap trials
`START_SIM_AT=<tk-12>` (full: `0.0`) with `kidnap_t kidnap_floor kidnap_x kidnap_y kidnap_z kidnap_yaw play_duration` from the trial; each trial writes cmd.txt with the exact command), then (ii) the unmapped-start set
```
env -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH -u LD_LIBRARY_PATH -u PYTHONPATH -u AMENT_CURRENT_PREFIX -u ROS_DOMAIN_ID bash -c \
  'source /opt/ros/jazzy/setup.bash; source install/setup.bash; exec python3 data/results/phase4/heldout_s11/kidnap/run_unmapped_trials.py \
   data/results/phase4/heldout_s11/kidnap/trials_unmapped_s11.yaml data/results/phase4/heldout_s11/kidnap/unmapped --modes full,lidar_hyp --domains 91,92'
```
(the same arguments as the main runner's cold trials, `COLD=1 START_SIM_AT=<t0> play_duration:=<play_s>` with play_s in bag seconds from the trial), then the scoring
```
python3 src/storeyloc_localization/scripts/eval_kidnap.py data/results/phase4/heldout_s11/kidnap/trials_s11.yaml data/results/phase4/heldout_s11/kidnap --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor
python3 data/results/phase4/heldout_s11/kidnap/eval_unmapped.py data/results/phase4/heldout_s11/kidnap/trials_unmapped_s11.yaml data/results/phase4/heldout_s11/kidnap/unmapped --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor
```
and the done-check (PRIMARY and SECONDARY lines in `kidnap/done_check.txt`). Wall time estimate about 1.5 h for 87 replays, extrapolated from the s10 run (75 replays in 64 min at two replays at a time; cold about 40 s, lidar_hyp/legacy kidnap about 71 s, a full kidnap replays from the bag start, about 1.13 x (tk + 28) s plus about 25 s start-up, so
the s11 full kidnaps with tk up to 617 s take up to about 12 min each; an unmapped-start replay about play_s + 20 s); not measured on s11.
Resume: a (mode, trial) with a DONE marker is skipped; a directory without DONE is moved to `<dir>.partial.<time>` (never overwritten or deleted). Outputs: `data/results/phase4/heldout_s11/kidnap/{full,lidar_hyp,legacy}/<trial id>/`,
`data/results/phase4/heldout_s11/kidnap/unmapped/{full,lidar_hyp}/<trial id>/`, `kidnap/results.json`, `kidnap/summary.md` (table first), `kidnap/eval.out`, `kidnap/unmapped/results_unmapped.json`, `kidnap/unmapped/summary_unmapped.md` (table first),
`kidnap/unmapped/eval.out`, `kidnap/done_check.txt`, `kidnap/driver.log`. (`eval_kidnap.py` treats every sub-directory of `kidnap/` as a mode; the `unmapped/` sub-directory holds no main-set trial ids and is skipped, checked on dev data.)

## Re-run policy
Re-runs only for an infrastructure failure (crash, no data, DDS / domain collision), documented with log evidence in `data/results/phase4/heldout_s11/kidnap/RERUNS.md`; never because of a result. A (mode, trial) that completed and produced poses is not repeated.

## Planner sign-off
Reviewed and accepted by the planner on 2026-11-26 at 07:58 IST, before any run on s11.
- `sha256sum -c` on the manifest: all 1567 entries OK. The manifest's sha256 is 7b3b7fbb0c6a7a4fa9c4021da52b493ea13f4871cf55f176b523b8c418caf388. s11/SHA256SUMS: OK.
- `compare_system_s10.sh`: PASS. All 1551 shared entries are identical to the s10 freeze and to the files on disk: binaries, sources, launch files, parameters, the map, the visual DB and the scripts. The system under test is the one that ran s10, unchanged.
- Checker results:
  - Recording s11: PASS. No timestamp gaps anywhere, including the first 60 s that overlapped a dev replay. 0.00 s inside walls.
  - Trials and generator: PASS. Every rule was re-verified with independent code. Generation is deterministic.
  - Harness: PASS.
- Disclosure 3, the four trials whose windows include ground truth in the stairwell or shaft: cold_s11_10, kidnap_s11_06, kidnap_s11_10 and kidnap_s11_11.
- Additional disclosure, from the checker: "mapped" means only that the mapping rig crossed into the room. The mapping keyframes in N1, S0 and S1 are within 0.85 m of the doorway. The s11 trials go up to 1.6 m deep in those rooms on floors 0 and 1, and up to 4.4 m deep into N1 on floor 2, which affects cold_s11_06, cold_s11_07, kidnap_s11_06 and kidnap_s11_07. Those windows can show the same weakness as s10, so they make the test harder, not easier. They stay in the set as generated.
- The done-checks are as stated above:
  - PRIMARY: full mode, cold >= 14/15 AND kidnap >= 14/15.
  - SECONDARY: unmapped starts in full mode, 0 trials with a wrong pose after t0.
- Re-runs are allowed only for an infrastructure failure (crash, no data, DDS/domain collision), documented with log evidence in kidnap/RERUNS.md, and never because of a result.
- Nothing else may run on ROS_DOMAIN_ID 91/92 during the run. No other replay may run at the same time.
