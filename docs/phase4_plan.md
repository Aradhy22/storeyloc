# Phase 4 plan: VIO + camera relocalization

Started 2026-11-25. Plan row: "ESKF node, stereo depth adapter, BoW/PnP reloc, degeneracy-aware weighting |
Kidnap recovery > 90 %; corridor ATE better than LiDAR-only".

## Goal and done-check

Goal: add camera+IMU motion tracking and camera relocalization so the robot (a) recovers its pose after a kidnap /
cold start with no initial pose and (b) beats LiDAR-only where LiDAR is geometrically degenerate.

Done when, on real simulation runs evaluated by script (same held-out protocol as Phase 3: manifest frozen with
sha256 before a one-shot run):
1. Kidnap recovery > 90 % over a frozen trial set (cold starts at random times + mid-run teleports), with a
   false-accept rate reported (a wrong pose published as confident counts as a failure).
2. In a geometrically degenerate corridor, ATE of the fused system < ATE of LiDAR-only (same localizer, same IMU
   preintegration) on a held-out run.

## Facts that shaped the plan (Phase 4 investigation)

- Saved StrataSLAM maps keep per-keyframe ORB keypoints+descriptors only in `lidar_camera_imu_baro`; the Phase 3
  map `p3_s06b` has none; no images, intrinsics, vocabulary or 3D points are saved. -> we build our own visual
  keyframe database from the mapping bag + StrataSLAM keyframe poses (no upstream change).
- Sim camera: one RGB-D 640x480, 60 deg HFOV, 15 Hz (`/rgbd/*`); no stereo -> the "stereo depth adapter" is not
  needed for the sim (RGB-D already gives depth); stereo stays a Phase 5 item for real datasets.
- World is textured (procedural PBR) except the floor-0 corridor, which is flat grey. Floors are visually identical.
- The existing corridor (16 m, ends always within LiDAR range) gave LiDAR-only 1.4 cm ATE: no headroom.
- Sim IMU has white noise only, no bias -> unrealistically easy for VIO.
- Stereo-inertial-slam (MIT, commit 3dee4bc): robocentric 18-state ESKF (Eigen only, ~500 LOC), fuses relative pose
  deltas, estimates biases + gravity. Its relocalization is proximity-based, so it cannot relocalize from nothing.
- lidar_localization_ros2: registration seed priority is odom-TF bridge > IMU preintegration > ...; a Hessian
  eigen-analysis exists but is wired only for NDT_OMP; small_gicp exposes the final information matrix H.
- Coordinator `searchPoseGlobal` (whole-floor grid, 0.75 m x 15 deg) is a ready LiDAR-only kidnap baseline.

## Design decisions

- New world `long_corridor`: 100 m x 2.8 m straight corridor, geometrically bare (no doors/furniture) but textured
  walls, end rooms with furniture; realistic MEMS IMU (white noise + per-run bias). The map for this world is a
  survey map built from ground-truth poses (disclosed: we test localization, not mapping).
- Kidnap with identical floors: floor comes from the barometer (absolute pressure vs the reference saved at mapping);
  a "floor unknown" mode is also reported to show cross-floor ambiguity honestly.
- Fusion into the localizer: VIO publishes odom->base_link (seed via the existing odom-TF bridge); a patch to
  lidar_localization_ros2 adds GICP Hessian degeneracy detection and solution remapping (degenerate directions keep
  the VIO seed).

## Tasks

| ID | Task | Check |
|---|---|---|
| T1 | `storeyloc_vio`: port the ESKF (credit MIT) + IMU buffer + gravity alignment + relative-pose update | unit tests on synthetic IMU trajectories (bias recovery, gap handling) |
| T2 | `storeyloc_vo`: RGB-D visual odometry (ORB + depth + PnP-RANSAC, frame-to-keyframe) + offline bag tool | drift vs ground truth on s01 measured by script |
| T3 | `storeyloc_reloc`: visual keyframe DB from mapping bag + keyframe poses; BoW place recognition + PnP | place-recognition recall on frames from other runs |
| T4 | `long_corridor` world, realistic IMU, scenarios, recordings (map run, dev, held-out), survey map | recordings + map exist, LiDAR-only degeneracy visible in a dev run |
| T5 | VIO node: IMU + VO through ESKF, publishes odom + TF | VIO drift on dev recordings |
| T6 | Localizer patch: GICP Hessian degeneracy + remapping; VIO seed | corridor dev run: fused vs LiDAR-only |
| T7 | Camera reloc in the coordinator (before the whole-floor grid), GICP-verified | kidnap dev trials |
| T7b | Multi-hypothesis relocalization (see below) | dev trials: success and false accepts vs T7, Phase 3 regression unchanged |
| T8 | Kidnap benchmark harness (cold starts + teleports), frozen manifest | harness runs, reports success/false-accept |
| T9 | Held-out runs, `docs/results/phase4.md`, README row | numbers from scripts, disclosed limits |

## T7 dev result and the T7b redesign (2026-11-25)

T7 (single-shot camera candidate + LiDAR verification + whole-floor grid fallback, 2-scan confirmation) on dev
recordings: cold start camera 8/9 (1 false accept) vs LiDAR-only 9/9; kidnap 6-8/9 depending on mode. No Phase 3
regression (s04 identical ATE). Failure causes:
1. Look-alike places inside a floor: a correct, LiDAR-verified camera candidate lost to two agreeing grid results at
   an aliased place 12 m away (cold_s03_3). Two independently acceptable but disagreeing hypotheses were not treated as
   ambiguity.
2. Undetected kidnap: the wrong pose fits the map as well as the true one (kidnap_s07_3), so fitness-based suspicion
   never fires; the camera only ran while lost.
3. Acceptance on the degenerate grey corridor axis (kidnap_s07_2).
4. The kidnap emulation (wrong /initialpose to the localizer only) leaves the coordinator's last good pose near the
   truth, so the Phase 3 local search recovers it trivially; this does not emulate a robot that was carried away.

T7b design: hypothesis tracking instead of single-shot acceptance.
- Proposals: camera candidates (incl. ambiguous ones) + top-N grid candidates + local candidates.
- Each hypothesis is propagated between scans by an odometry source that is not ground truth (VIO /vio/odom from T5),
  re-scored on every scan with the LiDAR cost, and pruned when it fails the ceilings.
- Accept only when one hypothesis survives a minimum travel/time while every competitor has died, and its registration
  is not degenerate.
- While tracking, a low-rate camera cross-check: a confident camera pose far from the tracked pose that LiDAR scores as
  well as the tracked pose opens hypothesis tracking with both (detects kidnaps that fit the map).
- Kidnap emulation fixed: the injected wrong pose becomes the coordinator's belief too (as with a wrong operator
  initialisation or a robot moved while its belief was frozen).

## Held-out results (2026-11-26, one-shot, frozen manifests)

- Tunnel t02 (manifest_tunnel sha 057fd678...6c81a): PASS. F2 (VIO seed + GICP degeneracy remapping) mean ATE
  0.238 m (3 repeats 0.221-0.261) vs L1 85.1 m, L2 42.5 m, F1 6.9 m; VIO alone 1.84 m. Checker-verified.
- Kidnap s10 (manifest_kidnap sha 10fa7981...34151): FAIL by the frozen rule. Full mode cold 12/15, kidnap 12/15
  (need >= 14/15 each); 0 false accepts, 0 wrong poses after recovery; 1 cross-check alarm (true), 0 false alarms.
  lidar_hyp cold 12/15, kidnap 11/15; legacy (Phase 3) kidnap 8/15 with 6 false accepts. All six full-mode failures
  are on floor 2 at GT t~309-337 (robot turning in place near the N0 door, ~(-8.0, 0.3)), where no hypothesis met the
  strict LiDAR ceilings (cost <= 0.05, inlier >= 0.9). No re-runs. The trials are clustered in time (not independent).
  Checker-verified: manifest 1560/1560 OK, 75 runs once each, eval reproduces byte-identically, an independent scorer
  matches all 30 full-mode trials, windows long enough (kidnap_s10_11 searched for 28 s after tk), no GT at runtime.
- After the result, s10 is spent as held-out and becomes dev data for diagnosing the floor-2 failures (T7c). Any fix
  must be validated on a NEW held-out recording; the s10 FAIL stays in the record.

## T7c diagnosis of the s10 failures and the T10 re-test (2026-11-26)

Diagnosis (checker PASS; data/results/phase4/s10_diagnosis/): all six failures start inside room N0, which the mapping
run s06 never entered on any floor (0 mapping keyframes in N0; s06 entered only N1, S0, S1). The s10 trial design
excluded only S2 on floor 1: its header assumed rooms visited by the dev runs s07-s09 were known, confusing "visited by a
dev run" with "in the map". In N0 the true pose fits the map at cost 0.10-0.14 / inlier 0.77-0.86 (corridor 0.01 / 1.00),
wrong look-alike places 7-8 m away fit better, and the camera DB (also from s06) returns confident wrong candidates. Not
rotation (turning = still). The system never accepted a wrong pose and fixed ~2.5 s after the robot re-entered mapped
space. Relaxing the ceilings fixes 0/6 (the aliases block each other via the 1.5x ratio rule) and raises false-accept
risk; camera evidence instead of ceilings fixes 0/6 with the highest risk. An oracle map completion (same-viewpoint scans)
fixes all six but is only an upper bound; realistic completions from other runs' door-axis views do not pass.
Also: 3 more trials started in N0 and passed only because the fix came before their deadline; cold_s10_06 passed at cost
0.048 (2.25 m from a keyframe): the ceilings have little margin > ~1.5 m from the mapping path; a corridor alias with 8
camera votes met the strict ceilings and was blocked only by the ratio guard.

Decision: no system change. Correct the trial design and re-test on a NEW recording with the s10 binaries:
| ID | Task | Check |
|---|---|---|
| T10a | scenario + recording s11 (new route; >= 120 s mapped time per floor; 3+ unmapped-room dwells; no wall clipping) | recording complete, SHA256SUMS, 0.00 s in walls; nothing run on it |
| T10b | coverage-aware generator: rooms with 0 mapping keyframes are unmapped (from the map, not from the localizer's score); main set excludes windows touching them; 5+5 per floor, >= 15 s apart; secondary unmapped-start set | dev test on s10/s09 flags N0 + S2 |
| T10c | runner + scorer for the unmapped set, s11 driver, manifest script, proof the system files equal the s10 manifest | dev test on s10 N0; guards refuse |
| T10d | freeze (planner sign-off), one-shot run, checker | done-check from the driver |
Primary done-check unchanged (full: cold >= 14/15 AND kidnap >= 14/15). Secondary: unmapped starts, full mode, 0 wrong
poses after t0; time to fix after leaving the unmapped room reported. The s10 FAIL stays in the record.
Integration build (storeyloc_vio/vo into the main install) is deferred until after T10d: it would change the frozen binaries.
T10 notes: the s11 recording's gz sim started at 07:22:32 while the last T10c dev replay (lidar_hyp, s10) ran until
07:23:08 (~35 s overlap at the start of the recording); check s11's sensor rates over its first minute before freezing.
A silent unmapped-start trial (no pose at all) counts as safe for the secondary criterion; the number fixed is reported.

### T10d result: s11 one-shot held-out run (2026-11-26, 07:59-09:28 IST): FAIL

Run: frozen manifest `data/results/phase4/heldout_s11/freeze/manifest_s11.sha256` (1567 entries, sha 7b3b7fbb...f388),
87 replays, each once, all exit 0, no re-runs. Checker PASS: the manifest still verifies, the eval reproduces byte-identically,
an independent re-score of 7 trials (4 failing, 3 passing) matches, there are no crashes or early ends, and vio_node failed static init in 2
full-mode cold starts (robot moving at start, documented fallback; both trials scored safe).

| mode / kind | success | false accepts (b) | wrong pose any time after tk/t0 | time-to-fix / recovery median / max [s] |
|---|---|---|---|---|
| full / cold | 14/15 | 0 | 0 | 2.10 / 8.40 |
| full / kidnap | 13/15 | 0 | 6 | 2.30 / 14.00 |
| lidar_hyp / cold | 14/15 | 0 | 0 | 3.70 / 9.88 |
| lidar_hyp / kidnap | 12/15 | 0 | 6 | 5.30 / 14.10 |
| legacy / kidnap | 9/15 | 3 | 8 | 4.20 / 11.00 |

Unmapped-start set (full): 1 of 6 trials with a wrong pose after t0 (unm_s11_05, 8 poses, max 16.0 m); time to fix
after the exit 1.46-4.22 s. lidar_hyp: 0 of 6 with a wrong pose, 2.16-14.85 s.

Done-check PRIMARY: cold 14/15 (pass), kidnap 13/15 (need 14) -> FAIL. SECONDARY: 1 of 6 (need 0) -> FAIL.

Failures (from events.log, checker-confirmed):
- kidnap_s11_01 (floor 0, 5.4 m offset): map verification rejected the injected pose at +0.05 s, but no search
  opened. The LiDAR tracker held a poorly fitting pose (cost ~0.2, inlier ~0.63), and that pose was published for 17 s
  (169 wrong poses). The count is identical in all three modes, so the cause is the shared tracking/lost logic. The camera cross-check
  ignored 7 better-fitting camera poses that were still above the strict ceilings, then opened a search at +17.0 s and fixed at +17.6 s.
- cold_s11_07 and kidnap_s11_07 (floor 2): correct poses only, but 17.1 s / 18.9 s to fix against the 10 s limit. Hypotheses
  stayed ambiguous (cost ~0.08 > 0.05 ceiling). Both are the deep mapped-room windows flagged as harder cases at freeze time.
- unm_s11_05 (floor 1, cold start in unmapped S3): 0.7 s before the exit, it accepted camera+grid hypothesis at 16 m from GT
  (cost 0.049 vs ceiling 0.05, inlier 0.96, 11 camera confirmations) in the look-alike part of the building. Lost was declared 2 s later,
  and the correct fix came 3.8 s after the exit. This is the thin ceiling margin disclosed at freeze time.

s11 is now development data, like s10. Both held-out FAILs stay in the record. Next step: the user decides between closing
Phase 4 with this result and one fix round (kidnap_s11_01's lost logic, unm_s11_05's acceptance margin) followed by a fresh
one-shot held-out recording s12.

## T11: one fix round and the s12 re-test (user chose option B, 2026-11-26)

Goal: fix the two failure causes found in s11, integrate everything into one main build, and test once on a fresh
held-out recording s12 with the s11 rules unchanged. ONE round only: if s12 fails, Phase 4 closes with the record.
- Fix 1 (kidnap_s11_01): a pose that the coordinator's own verification scores badly (cost ~0.2, inlier ~0.63) must not
  be published for long. Detect it and switch to hypothesis tracking.
- Fix 2 (unm_s11_05): no acceptance of a hypothesis that only just meets the ceilings (cost 0.049 vs 0.05) without extra
  evidence.
- Not in scope: the slow fixes deep in mapped rooms (cold_s11_07, kidnap_s11_07). The fixes must not make them worse.

Fix-round done-check (dev data only: s10 and s11 are both development data now; all trials re-run with the fixed system):
- D1 (revised after T11a, see below): in s10+s11 full mode, no stretch of published wrong poses longer than 3.0 s after a detection (s11 had 17.1 s in
  kidnap_s11_01); false accepts stay 0.
- D2: s11 unmapped set, full mode: 0 trials with a wrong pose after t0.
- D3: success counts per set and kind not lower than before (s10 cold >= 12, kidnap >= 12; s11 cold >= 14, kidnap >= 13).
- D4: no regression in normal tracking. Full mode on whole Phase 3 recordings (no kidnap) gives no new lost/search events
  vs the pre-fix binaries, with ATE within +10 %. `PHASE3=1` on s04 is identical to the Phase 3 results.json.
- D5: integrated build. `scripts/build.sh` and `scripts/test.sh` pass with 0 failures. Full mode runs from the main install
  alone (no install_vio5 overlay), and before the fix it gives the same verdicts as the overlay build.

Held-out done-check for s12 as first planned (same as s11): PRIMARY full mode cold >= 14/15 AND kidnap >= 14/15; SECONDARY 0 wrong
poses after t0 in the unmapped-start set (full mode). The trial generator and eval are unchanged; only the seed and the recording are new.

User decision (2026-11-26, after the s11 result and the T11a design, before the fixes were run and before s12 was evaluated), paraphrased:
the owner decided that 13/15 is acceptable because the two misses recovered late rather than failing.
- s11 record: the frozen rule FAIL (kidnap 13/15 vs >= 14/15) stays in the record, unchanged. The project owner accepts 13/15 on the stated
  grounds. Nuance for the write-up: kidnap_s11_07 is purely slow (0 wrong poses, correct at +18.9 s). kidnap_s11_01 published a wrong pose
  for 17 s after a detection, then recovered correctly at +17.6 s; Fix 1 addresses this. Neither had a false accept (b).
- s12 acceptance rule (owner's rule; fixed now, before the freeze; s12 unseen). In full mode, for cold starts and kidnaps each:
  - >= 13/15 successes;
  - every non-success is "slow but safe": a correct pose before its window ends and 0 wrong poses after that recovery;
  - for ALL trials, false accepts (b) = 0 and wrong-pose exposure after a detection <= 3.0 s;
  - SECONDARY unchanged: 0 wrong poses after t0 in the unmapped-start set.

  The first-planned rule (>= 14/15 each) is still computed and reported next to it, as is the whole-run wrong-pose count (D6). The done-check
  block of the s12 driver is extended to compute both; it is written and frozen before the run.

| ID | Task | Check |
|---|---|---|
| T11a | Diagnose both causes in the code and on all dev data; design the rules with thresholds (no code change) | design note: rule, thresholds, and counted effect on dev data (wrong poses removed, correct ones delayed, false lost) |
| T11b | s12 route (rules fixed below) + recording (install_sim4) + validation | bag + GT + SHA256SUMS, validator passes, sensor rates OK, 0.00 s inside walls |
| T11c | Snapshot the pre-fix binaries (install_p4s11) + integration build (vio/vo/reloc + patched localizer in the main install) | D5 |
| T11d | Implement both fixes + unit tests | tests pass, design followed |
| T11e | Dev validation: s10+s11 (full, lidar_hyp, legacy), unmapped set, normal-tracking regression | D1-D4 |
| T11f | s12 trials (s11 generator, new seed), freeze, planner sign-off, one-shot run, checker | done-check from the driver |
| T11g | `docs/results/phase4.md`, README row, held-out scripts into git, commit + push | checker + planner review |

T11b result (checker PASS, 2026-11-26): s12 was recorded 14:01-14:13 (domain 93, install_sim4), scenario
`s12_heldout_kidnap3.yaml`, 637.7 s, GT t = scenario t + 5.50 s.
- Hashes: mcap 466927ef...0e922, GT 94cab08e...75223.
- Route: start f0 (1.0, -0.6) facing north. Floor 0, elevator to 1 at GT 149.7, stairs to 2 at 454.8.
- Unmapped dwells: f1 N2 273.3-304.1, f1 N3 316.2-341.6, f2 S2 525.2-550.6. None of these (floor, room) pairs was visited by s01-s11.
- Deep visits to every enterable mapped room. 0.00 s inside walls; clearances 0.433 m (walls) / 0.868 m (furniture). Rates nominal, no gap > 0.26 s.
- Validated with the metadata-only held-out validator (as s11). The stock validator can run at freeze time.

Disclosures for the s12 write-up:
- (a) The first two floor changes (elevator 0->1, stairs 1->2) are the same as s10's first two. The order as a whole differs from s10 and s11.
- (b) The floors are identical, so f1 N2 and f2 S2 have the same geometry as dev dwells (s11 f2 N2, s10 f1 S2).
- (c) The legs are chained into continuous cruise paths with fewer stops than s11 (same speeds; peak yaw 2.0 vs 2.3 rad/s).
- (d) Only ~12 s of corridor lies between the N2 exit and the N3 entry. Unmapped-start windows from N2 will likely also enter N3,
  which is harder than in s11. The generator stays unchanged.

T11a result (design note `data/results/phase4/t11a_design/design.md`, 388 dev runs; checker pending):
- Fix 1 (poor tracking quality): a 10-scan median with verification inlier < 0.70 or cost > 0.17, within 2.0 m of a mapping keyframe,
  sustained 2.0 s, declares lost. Effect: 0 false lost over 32,442 s of correct tracking; s11_01 wrong-pose exposure drops from 17.15 s
  to 2.55 s; NO verdict change. s11_01 stays FAIL: the correct pose meets the strict ceilings only 15.9 s after the kidnap.
- Fix 2 (marginal accept): an accept with cost > 0.040 and inlier <= 0.965 waits until the fit has held for 2.5 s. It blocks 3/3 wrong
  accepts (2 independent episodes) and delays 7 correct accepts by 2.5-4 s. The margins are thin.
- So both fixes are SAFETY fixes. The primary failures (recoveries slower than the limit far from the mapping path: s10 floor 2,
  s11 cold_07, kidnap_01, kidnap_07) stay. T7c showed that relaxing the ceilings or using camera evidence fixes 0/6 and adds risk; only more map
  coverage helped. The s12 primary result therefore depends on how many such slow cases s12 contains.
- D1 revised (planner, after measurement, before any fix was run): 1.0 s is not reachable without false lost events. Correct
  tracking has poor-fit stretches of up to 1.0 s, so a 2.0 s persistence is needed for margin. New D1: wrong-pose exposure after a detection <= 3.0 s.
- New finding, disclosure: in s11 FULL mode, kidnap_s11_14 and _15 (one episode, the replay from the bag start) had an UNSCORED
  wrong-pose episode BEFORE tk. At 553.3 (robot just inside unmapped S3), a camera cross-check false alarm opened hypothesis
  tracking and accepted the look-alike (cost 0.047, inlier 0.95). Wrong poses were published for ~31 s. The frozen scoring counts only after tk,
  so the s11 table's "0 false accepts" holds for the scored windows only. Fix 2 blocks it on dev data.
- T11a checker: PASS with caveats.
  - (A) After Fix 2 blocks the S3 pre-tk accept, the session does not resume the tracked pose: in S3 it scores above keep_max_cost 0.10 and is
    pruned, so a lost search with withheld poses follows. This is safe but silent for ~30 s, and the path is untested.
  - (B) Fix 1's "0 false lost" needs the quality window reset whenever the coordinator is gated (stairs/elevator) or not Tracking.
    Otherwise there are 14 false triggers on correct stairs poses. This is a hard implementation requirement.
  - (C) lidar_hyp cold_s11_09 may flip (not the primary mode).
  - Follow-up sent to the T11a worker: correct the note and evaluate "Fix 3", a camera cross-check keyframe gate: no cross-check while the
    tracked pose is far from every mapping keyframe, since the camera DB cannot contain places the mapping run never saw.
- T11a follow-up (design.md updated; follow-up checker PASS, all numbers reproduced). Planner decisions:
  - Fix 1 with map-support radius R = 1.5 m (the same dev result as 2.0 m, wider margins in unmapped S3).
  - Fix 2 as designed.
  - Fix 3 (new): skip the camera cross-check while the tracked pose is > 1.3 m from every mapping keyframe, because the camera DB cannot
    contain places the mapping run never saw. On dev data it removes both false alarms (the S3 episode in kidnap_s11_14/15) and loses one true
    alarm (s11_01), which Fix 1 catches 14.6 s earlier. So Fix 3 is valid only together with Fix 1. Margins: 0.25 m above the highest kept
    true line, 0.30 m below the S3 line. It rests on one false-alarm episode and four true-alarm episodes (disclosed).
  - All three are off under PHASE3=1. T11d (implementation) started in parallel with the follow-up check.
- D6 (new): in all full-mode dev replays, count wrong poses over the WHOLE replay, including before tk. The s11_14/15 episode must be gone.
  For s12 the same whole-run count is reported, defined before the freeze; it is not part of the done-check.

T11c result (checker PASS, 10/10 checks): one main build (18 packages, Release, `--base-paths src`; patched localizer with
new parameters off); `scripts/test.sh` gives 767 tests, 0 failures, 16 skipped (upstream pytest).
- Full mode runs from the main install alone. 6/6 equivalence verdicts match the frozen s11 results (cold_s11_07 time-to-fix 16.5-17.1 s
  over 3 runs: replay timing noise). `PHASE3=1` s04 results.json is identical.
- Snapshots (`cp -aL`, no symlinks): install_p4s11 (frozen s11 binaries, manifest OK) and install_p4pre (integrated, pre-fix).
- Pre-fix normal-tracking baseline, full mode, whole runs: ATE s04 0.045, s05 0.041, s09 0.046 m, 0 lost.
- s11: ATE 0.681 m, including a 16.03 m wrong-pose episode of ~1 s at 584.3. It is the same S3 look-alike: a cross-check false alarm at 553.5, then a lost search,
  then a borderline accept (cost 0.050, inlier 0.96). This is the reference for D4 and D6.
- The frozen s10, tunnel and s11 drivers still match their manifests (checked by the planner after T11c).

T11d result (checker PASS, no bugs found): the three rules are implemented in storeyloc_multifloor.
- Launch args `quality_gate`, `marginal_accept` and `crosscheck_kf_gate` default to true. Fix 3 is forced off when Fix 1 is off. PHASE3=1 turns all three off.
- 31 new unit tests. Clean build, then `scripts/test.sh`: 798 tests, 0 failures. The first test run hung on a DDS integration test after
  the Wi-Fi IP changed; it passes with `scripts/env_localhost.sh`. T11g will make test.sh source it by default.
- PHASE3=1 s04 results.json is byte-identical.
- Smoke (full mode):
  - kidnap_s11_01: a Fix 1 lost event at tk+2.5 s; whole-run wrong poses 169 -> 22; still FAIL on recovery time (17.7 s).
  - unm_s11_05: deferred and the hold broke; wrong poses 8 -> 0 (SAFE).
  - kidnap_s11_14: the cross-check paused at the S3 entry (552.2); whole-run wrong poses 314 -> 1 (the injected pose only); SUCCESS.
    No Fix 1 event in its 630 s replay, which includes stairs and elevator rides.

Frozen copy of the fixed build: `install_p4fix/` (cp -aL, floor_coordinator_node sha256 48f6bec1...). T11e and s12 both run this build.
T11e (dev validation, ~98 replays, driver detached) and T11f-prep (s12 trials with the UNCHANGED s11 generator, seed 20261128; driver with
the extended done-check; freeze scripts; draft manifest) started in parallel, 2026-11-26 ~20:15. The s12 freeze is signed only after T11e passes.

T11e result (dev validation, 132 trial runs + 4 tracking runs, 20:02-22:34, no re-runs; checker pending): D1-D4 and D6 all PASS.
- D1: max exposure after detection 2.29 s (was 17.10); false accepts 0.
- D2: unmapped full 0/6 (was 1/6).
- D3: full s10 12/12 and s11 14/13, unchanged.
- D4: s04/s05/s09 poses bit-identical to pre-fix; s11 tracking ATE 0.681 -> 0.059 m, its wrong-pose episode gone.
- D6: 0 pre-tk wrong poses in all 30 full kidnap replays (was 313/323 in kidnap_s11_14/15).
- Only verdict change: lidar_hyp cold_s11_09 SUCCESS -> FAIL. Fix 2 deferred a correct marginal accept; the fix came at 15.7 s, 0 wrong poses.
  This was the predicted risk; full mode is unaffected (camera confirmation, 1.8 s). Disclosed.
- s11 owner-rule view (full): met. Cold 14/15, kidnap 13/15, all misses slow but safe, max exposure 2.29 s, unmapped 0 wrong.
T11f-prep (checker PASS, 8/8): s12 trials by the unchanged s11 generator (seed 20261128; regenerated identically by the checker), driver
= s11 driver + the owner-rule block + whole-run counts, with the planner's wrapper edit (-u VIO_PREFIX -u VIO -u PHASE3). The freeze doc's stale text is fixed.

T11e checker: PASS (8/8; devcheck and eval reproduce byte-identically; independent spot checks agree; worst stretch 2.25 s).
T11f: s12 freeze SIGNED 2026-11-26 23:16 IST. Manifest `data/results/phase4/heldout_s12/freeze/manifest_s12.sha256`, 2997 entries,
sha256 8511981f...7547. install == install_p4fix (1308/1308). The one-shot run started right after the sign-off.

### T11f result: s12 one-shot held-out run (2026-11-26 23:17 - 2026-11-27 ~00:41 IST): FAIL (both rules)
Infrastructure (planner check): 87/87 DONE = 0, no "process has died", no timeouts; the manifest still verifies after the run
(`sha256sum -c` exit 0, manifest sha256 unchanged). The trials without poses (cold_s12_12, kidnap_s12_06/08) ran to the end of
their windows, lost with live hypotheses: system behaviour, not infrastructure. No re-run.
- First-planned rule (full): cold 10/15, kidnap 9/15 (need >= 14/15) -> FAIL. Secondary unmapped 0/6 wrong -> PASS.
- Owner's rule: cold (1) 10/15 FAIL, (2) 4/5 slow-but-safe FAIL (cold_s12_12: no pose), (3a) 0 PASS, (3b) 0.00 s PASS;
  kidnap (1) 9/15 FAIL, (2) 4/6 FAIL (kidnap_s12_06, _08 never recovered), (3a) 0 PASS, (3b) 17.90 s FAIL (kidnap_s12_12
  17.90 s, max err 19.7 m; kidnap_s12_13 3.25 s); secondary PASS -> FAIL.
- Whole run (full): 6/30 main-set runs with wrong poses besides the injected one (kidnap_s12_02, 03, 06, 09, 12, 13; all at/after
  tk, 0 before tk); unmapped 0/6.
- Modes: full cold 10/15, kidnap 9/15; lidar_hyp cold 7/15, kidnap 4/15; legacy kidnap 8/15 (1 false accept).
T11f checker: PASS (5/5). Freeze verifies and predates the run (sign-off 23:16, first run file 23:17:24; newest manifest-listed
mtime 20:23); single run (one main-set and one unmapped-set start in driver.log, nothing under the run dirs older than 23:17, no
RERUNS.md); 87/87 DONE = 0; the frozen scorers regenerate done_check/summary/eval byte-identically on a scratch copy; an
independent re-score reproduces 10/15, 9/15, 17.90 s, 3.25 s, 19.71 m, unmapped 0/6 and the whole-run 6/30. Note: in
kidnap_s12_02/03/06/09 the whole-run "other wrong poses" are 0.2-0.75 s blips right at tk (the localizer's own pose just after the
injection); only kidnap_s12_12 (~20 s) and _13 (19 poses) are long.
Read-only diagnosis (scout; key claims spot-checked by the planner: fixes on in launch.log, 0 "sustained poor tracking quality"
and 0 "marginal" events in all 30 full s12 trials vs 4 quality-gate events on dev, 95 "cross-check paused", kidnap_s12_12 in tracking
until "localizer lost: poor match" at 590.25 s, RELOC_FIX camera+grid 590.86 s). Scratch scripts: scratchpad/s12_diag/.
- One common cause for all 11 failures: the true robot was deep inside a mapped room (N1, S0, S1). Those rooms count as "mapped"
  (>= 1 keyframe inside, mapped_mask.py), but their keyframes lie only ~1 m past the doorway while the rooms are ~10.8 m deep.
  The s12 route rule kept "the deep parts far from the corridor" (fixed before recording), so s12 windows are far deeper than
  s10/s11: fraction of trial windows > 3 m from keyframes s10 0.00/0.00, s11 0.13/0.11, s12 0.46/0.56 (cold/kidnap); trials
  reaching >= 6 m: 0, 0, 12+14 of 30. Whole route > 3 m from keyframes: 5 %, 18 %, 39 %; > 6 m: 0, 0, 19 %.
- kidnap_s12_12 (17.9 s): the coordinator stayed in tracking and published the localizer's own poor scan matches (fitness 0.16-1.4)
  while the true robot was 2.4-9.1 m deep in S1; 68/100 published poses were > 1.5 m from every keyframe, where Fix 1 does not
  judge (longest run within 1.5 m: 0.4 s vs 1.0 s grace + 2.0 s); gaps 1.1 s < verify_patience 1.2 s; the poor-fit rule is
  suppressed for 1 s after a verified scan; Fix 3 paused the camera cross-check (> 1.3 m from keyframes). Lost at 590.25 s, fixed
  at 590.86 s back in the corridor. kidnap_s12_13: same mechanism, shorter (19 poses, ended by a map-verification correction).
  So Fix 1 + Fix 3 leave a gap exactly where a wrong pose is far from keyframes.
- kidnap_s12_06/08 and cold_s12_12 (no fix): robot 8.4-9.4 m deep in S0/N1 for the whole window; a grid hypothesis within
  0.1-0.4 m of GT existed almost continuously but with cost 0.08-0.12 (ceiling 0.05), and a shifted identical room scored better;
  "waiting: best fails the strict ceilings" (safe). Camera correct only near the door.
- Slow recoveries (kidnap 05/09/15, cold 02/05/07/15): all fixed only when the robot walked back to within ~1.2 m of keyframes.
- Camera candidate correctness vs distance to keyframes (all 30 trials): 96 % (< 1 m), 51 % (1-2 m), 25-29 % (2-4 m), 6 % (4-6 m),
  0 % (2/488, 6-10 m). Trials starting near keyframes fixed in 1.8-4.6 s. Not floor-specific (floors 0, 1, 2).
- The trial generator excludes never-entered rooms, not depth inside mapped rooms.

T11g (close-out, 2026-11-27):
- T11g-1: archival copies in docs/results/phase4/ (92 byte-identical copies + README.md + COPIES.sha256, 2.4 MB); scripts/test.sh
  now sources scripts/env_localhost.sh; fresh run 798 tests, 0 errors, 0 failures, 16 skipped (strataslam_tools), exit 0.
  Checker PASS (A1-A5, B1-B2).
- T11g-2: docs/results/phase4.md + README row (writer corrected the brief: s11 held-out unmapped was 1/6 FAIL; full ties
  lidar_hyp on cold for s10/s11). Checker round 1 FAIL (owner paragraph called both s11 misses slow-but-safe although
  kidnap_s11_01 had 17.10 s of wrong poses; wrong trial spacing; minor: false-accept (b) caveat, quote, order, s10 depth point,
  notice path, import_sources, floor-estimator wording + pressure-drift limitation, test re-run, PREP_NOTES pre-freeze depth note).
  Fixed by the same worker; checker round 2 PASS (11/11, no regressions, 26/26 links).
- Planner final review done. Phase 4 CLOSED 2026-11-27 (user's option B): done-check item (2) corridor PASS (held-out tunnel);
  item (1) kidnap recovery FAIL on s10, s11 and s12 (full mode 12/15+12/15, 14/15+13/15, 10/15+9/15); owner's rule on s12 FAIL.
  The s12 diagnosis (deep windows in mapped rooms; Fix 1 / Fix 3 radius gap) is recorded as open problems, not acted on.

Deferred until Phase 4 is complete (the user's request): the Phase 4 RViz results viewer. A worker was stopped part-way through it. Its
unreviewed draft files are parked in `data/results/phase4/viz_wip/` (not in src/, not committed).

s12 route rules (fixed before recording, so the route is not shaped around the system):
- Same style as s11: cruise 0.8-1.0 m/s, stairs 0.4 m/s, same clearance checks, 0.00 s inside walls, ~600-650 s.
- Floor order differs from s10 and s11. Start pose differs from s06-s11.
- Mapped rooms N1, S0 and S1 are visited on every floor where they can be entered, including the deep parts far from the
  corridor (the hard case is kept).
- Three dwells in unmapped rooms not used for s11's dwells, in the same style as s11 (4 m beyond the door, sideways leg,
  turn, 3 s stop), each followed by >= 60 s in mapped space.
- Blinding as for s11: no localization, replay or image viewing on s12 before the freeze.

## Notes for the write-up (disclosures found during Phase 4)

- Scenario flaw (found while making s10, measured in T9a): the rig (no collision geometry in the sim) passes through
  walls. s08/s09: the first walk after an elevator segment starts at the cabin centre (-13.58, 2.6) and goes
  diagonally through the shaft/corridor wall. s07 (and the mapping run s06): the floor-0 walk into room N1, which has
  no door on floor 0. Strictly inside wall boxes 0.4 s (s07, of 485 s), 2.8 s (s08, of 563 s), 2.4 s (s09, of 587 s),
  0.34 s (s06). Erratum added to docs/results/phase3.md. s01-s05, s10 and the corridor/tunnel recordings: 0.00 s.
- VERIFIED (T5 checker): the sim rig vibrates along its travel axis while moving: accel std on body x 1.61 m/s^2 in
  c01 cruise (0.035/0.030 on y/z, 0.031 at rest), 0.73 m/s^2 on s01 (old IMU), dominated by 50 Hz and 100 Hz lines =
  a gantry rig/driver artifact, not real IMU behaviour. The VIO sim_rig profile inflates accel x noise x50 (tuned on
  c01), which discards along-track accelerometer information, so the IMU-bridging numbers are likely pessimistic.
- VIO pose covariance is optimistic (c01 1 s windows NEES6 median 20.5 vs 5.35 expected).
- 100 m corridor (long_corridor): degenerate for LiDAR only because of the localizer's 30 m crop; NDT_OMP + IMU at
  scan_max_range 60 gives 0.042 m ATE on c01. The fair corridor test is the 300 m long_tunnel (ends beyond the 100 m
  sensor range in the middle 100 m).
- Held-out tunnel run: the s10 kidnap held-out run overlapped t02 F2_rep3 and all c02 runs (planner's scheduling
  decision, deviating from the frozen "one replay at a time"); see data/results/phase4/heldout/tunnel/RERUNS.md.
