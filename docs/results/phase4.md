# Phase 4 results: VIO + camera relocalization (2026-11-27)

**Goal:** add camera + IMU motion tracking and camera relocalization, so the robot (a) recovers its pose after a kidnap or a cold start with no initial pose, and (b) beats LiDAR-only where LiDAR is geometrically degenerate.
**Done when** (the Phase 4 plan, same held-out protocol as Phase 3: manifest frozen with sha256 before a one-shot run): (1) kidnap recovery > 90 % over a frozen trial set (cold starts at random times + mid-run teleports), with the false-accept rate reported (a wrong pose published as confident counts as a failure); (2) in a geometrically degenerate corridor, the ATE of the fused system is below the ATE of LiDAR-only (same localizer, same IMU preintegration) on a held-out run.

## Verdict

| Done-check item | Result | Numbers |
|---|---|---|
| (2) degenerate corridor: fused ATE < LiDAR-only, held-out | **PASS** (tunnel t02) | F2 (VIO seed + GICP degeneracy remapping): mean ATE **0.238 m** over 3 runs (0.221-0.261) against 42.527 m for the best LiDAR-only config (L2; L1 85.086 m). Mean strict lost fraction 0.139 (F2) against 0.772 (L2) |
| (1) kidnap recovery > 90 %, false accepts reported | **FAIL** on s10, s11 and s12 (three one-shot held-out sets) | Rule: full mode, cold-start success >= 14/15 AND kidnap success >= 14/15. s10: cold 12/15, kidnap 12/15. s11: cold 14/15, kidnap 13/15 (and unmapped-start secondary 1 of 6 wrong). s12: cold 10/15, kidnap 9/15 |

Item (2) was met on the held-out tunnel run. Item (1) was not met on any of the three held-out sets (full-mode kidnap success 12/15, 13/15 and 9/15). Each set is spent once it has been run: s10 and s11 became development data for diagnosis and the fix round, and s12, the last test, was only diagnosed afterwards (no tuning, no re-run).

**The owner's decision and the rule that came from it.** After the s11 result (kidnap 13/15 against the frozen 14/15) and the T11a design, and before the fixes were run or s12 was evaluated, the owner decided (2026-11-26), verbatim: "kidnap (13/15) is good enough because other two also dont fail it just take a more time to recover". The s11 record is unchanged (the frozen rule says FAIL); the owner accepts 13/15 on the stated grounds, that the two misses take more time to recover rather than fail. Only one of the two was purely slow: kidnap_s11_07 published 0 wrong poses and was correct at +18.9 s, but kidnap_s11_01 published wrong poses for 17.10 s after a detection (169 poses) before recovering correctly at +17.6 s. That second case is what Fix 1 and clause (3b) of the owner's rule later targeted. From that decision an acceptance rule was written for s12, **after the s11 results were known** and before the s12 freeze. In full mode, for cold starts and kidnaps each: (1) >= 13/15 successes; (2) every non-success is "slow but safe" (a correct pose before the scored window ends and 0 wrong poses after that recovery); (3) for all trials, false accepts (b) = 0 and wrong-pose exposure after a detection <= 3.0 s; secondary: 0 wrong poses after t0 in the unmapped-start set. The first-planned rule (>= 14/15 each) was computed next to it. Applied to the fresh, frozen s12 run, **both rules FAIL**: cold 10/15, kidnap 9/15, three trials that never produced a correct pose, and one 17.90 s stretch of wrong poses after a detection (kidnap_s12_12).

**What held up.**
- **0 false accepts by the frozen (b) definition** in full mode on every set, cold and kidnap (s10 0, s11 0, s12 0). (b) does **not** count wrong poses published between a detection and the first relocalization event: kidnap_s11_01 published wrong poses for 17.10 s (169 poses) and kidnap_s12_12 for 17.90 s (max error 19.7 m), both with (b) = 0. Nor does it cover the unmapped-start set: on s11, 1 of 6 starts accepted a wrong pose 16 m off (unm_s11_05). On s12 the cold starts published no wrong pose at all (0.00 s), and no trial published a wrong pose after its recovery. Further caveats are under "Known limitations" (s11's unscored pre-tk episode, s12's whole-run count).
- **Unmapped-start sets** (cold start inside a room the map does not contain): s12 **0 of 6** wrong in full mode (PASS). s11 was **1 of 6** on the held-out run (unm_s11_05: 8 wrong poses, max 16.03 m; secondary FAIL); the 0 of 6 on s11 comes from the post-fix dev re-run, which is development data, not a held-out result.
- **Full mode against the baselines** (lidar_hyp = hypothesis tracking without camera, cross-check and VIO; legacy = Phase 3 single-shot search). Full is never worse than a baseline on any set, strictly better on kidnap on all three sets and on cold start on s12, and **tied** with lidar_hyp on cold start on s10 and s11:

| set | full cold | full kidnap | lidar_hyp cold | lidar_hyp kidnap | legacy kidnap (false accepts) |
|---|---|---|---|---|---|
| s10 | 12/15 | 12/15 | 12/15 | 11/15 | 8/15 (6) |
| s11 | 14/15 | 13/15 | 14/15 | 12/15 | 9/15 (3) |
| s12 | 10/15 | 9/15 | 7/15 | 4/15 | 8/15 (1) |

On s12 the lidar_hyp baseline ran with the three T11 safety rules on (see below), so it is not the same baseline as on s10 and s11. All sets are one building in simulation.

## What was built
New packages in `src/`, plus a patch to the localizer. All of it is Phase 4; Phase 3 behaviour is reachable with `PHASE3=1`.

| Component | What it does |
|---|---|
| `storeyloc_vo` | RGB-D visual odometry: ORB features + depth + PnP-RANSAC, frame to keyframe. Sim camera: one RGB-D 640x480, 60 deg HFOV, 15 Hz (no stereo, so the planned stereo depth adapter was not needed in simulation) |
| `storeyloc_vio` | Visual-inertial odometry: the 18-state robocentric error-state filter ported from Stereo-inertial-slam (MIT, credited in `src/storeyloc_vio/THIRD_PARTY_NOTICES.md`), IMU buffer, still-window gravity initialisation, VO delta as relative-pose update, LOST handling. Publishes `/vio/odom`. The `sim_rig` profile is tuned on one corridor recording (see limitations) |
| `storeyloc_reloc` | Camera relocalization. Visual keyframe database built **offline from the mapping bag plus the StrataSLAM keyframe poses** (the saved Phase 3 map keeps no images or descriptors): ORB descriptors + 3-D points per keyframe, bag-of-words place recognition, descriptor matching with ratio test, PnP-RANSAC + LM refinement. DB for the map `p3_s06b`: 1457 keyframes (488 / 507 / 462 per floor), 9937 words (`data/maps/p3_s06b_visual/stats.json`) |
| localizer patch | `patches/lidar_localization_ros2/0001-gicp-hessian-degeneracy-and-solution-remapping.patch`: per-scan GICP Hessian degeneracy detection and optional solution remapping (degenerate directions keep the VIO seed). Off by default. Used in the tunnel test (F2) |
| hypothesis tracking (`storeyloc_multifloor`, `hypothesis_set`) | Replaces single-shot acceptance. Proposals (camera candidates incl. ambiguous ones, whole-floor grid candidates, local candidates, the tracked pose) are kept as hypotheses, propagated between scans by `/vio/odom` (never ground truth), re-scored on every scan with the LiDAR cost and pruned. A pose is accepted only if it meets the strict ceilings (cost <= 0.05, inlier >= 0.9), beats every live competitor by 1.5 x in cumulative cost, has motion evidence (1 m or 30 deg) or two independent camera confirmations or 1.5 s / 10 scans of static survival, and is not degenerate (a flat fit needs camera confirmation) |
| camera cross-check | While tracking, about 1 Hz: a camera pose inside the strict ceilings that disagrees with the tracked pose by more than 1.5 m / 20 deg and scores no worse than 1.2 x the tracked pose + 0.003 counts as a disagreement; 2 within 5 s open hypothesis tracking with both (8 s timeout) |
| T11 safety rules | Three rules added in the fix round (below), launch args `quality_gate`, `marginal_accept`, `crosscheck_kf_gate`, default on, all off under `PHASE3=1` |

Floors are identical, so the cold-start floor comes from the absolute barometric pressure against the per-floor reference saved at mapping time (`make_floor_pressure.py`). The estimator logic of `storeyloc_floor_belief` is unchanged; an additive cold-start initialisation was added to it (`initial_floor < 0`: the floor comes from the absolute pressure against the mapping-time per-floor reference), with unit tests.

**The three T11 safety rules** (design note `data/results/phase4/t11a_design/design.md`, not copied here; thresholds from `floor_coordinator.hpp` / `hypothesis_set.hpp`):
- **Fix 1, quality gate.** The median over the last 10 scans of the published pose's own map-verification fit is poor (inlier < 0.70 or cost > 0.17), the pose is within 1.5 m of a mapping keyframe, continuously for 2.0 s (1.0 s grace after any reset) -> "localizer lost", withhold poses, start the lost search. The window is reset while the coordinator is gated (stairs, elevator) or not tracking.
- **Fix 2, marginal accept.** A hypothesis accept with window-mean cost > 0.040 and inlier <= 0.965 must hold its fit for 2.5 s (window-mean cost <= 0.05, every scan inlier >= 0.90 and cost <= 0.08) before it is published.
- **Fix 3, cross-check keyframe gate.** No camera cross-check while the tracked pose is more than 1.3 m from every mapping keyframe (the camera database cannot contain places the mapping run never saw). Valid only together with Fix 1; forced off when Fix 1 is off.

**The three evaluation modes** (same trials in each; `run_kidnap_trials.py`):

| mode | what |
|---|---|
| `full` | the system under test: hypothesis tracking + camera proposals + camera cross-check + VIO (`reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true`) |
| `lidar_hyp` | baseline: hypothesis tracking only, no camera, no cross-check, no VIO (`reloc_odom_topic:=none`, stationary fallback) |
| `legacy` | baseline: Phase 3 behaviour (`PHASE3=1`: single-shot searches, no hypotheses, no camera); kidnap trials only (Phase 3 cannot cold start) |

Development history of the design (dev recordings, before any held-out run): the first version (T7, single-shot camera candidate + LiDAR verification + whole-floor grid fallback) got cold start 8/9 with 1 false accept against 9/9 for LiDAR-only, and kidnap 6-8/9. The failures (look-alike places, kidnaps that fit the map as well as the true pose, acceptance on the degenerate grey corridor axis, and a kidnap emulation that left the coordinator's last good pose near the truth) led to the hypothesis tracking above (T7b) and to injecting the wrong pose into the coordinator's belief as well as the localizer.

## Evaluation method and held-out protocol
- **Frozen manifest, one shot.** Before each held-out run a sha256 manifest of the inputs (recording, map, visual database), the binaries, sources, launch files, parameters, trial files, runner and scoring scripts and the driver was generated, verified (`sha256sum -c`) and signed by the planner. The driver refuses to start without `HELDOUT_RUN=1` and a manifest that verifies. Each (mode, trial) ran **once**.
- **Re-runs only for infrastructure failures** (crash, no data, DDS or domain collision), never because of a result, and recorded in `RERUNS.md`. None were needed on any held-out set. **No tuning on held-out data**: a spent set becomes development data, and any fix has to be validated on a new recording.
- **Independent checking.** Every held-out run, the T7c diagnosis and the T11 fix-round steps were re-verified by a separate checker agent (statuses in `docs/phase4_plan.md`): manifests still verify after the run, run counts and exit codes, the frozen scorers regenerate the done-check byte-identically, and an independent re-score of trials matches.
- **Ground truth** is used only to place trials and to score; `/rig/odom` is never played or subscribed in a trial.

| Set | Recording | Frozen (IST, 2026-11-26) | Manifest sha256 (prefix) | Entries | Replays |
|---|---|---|---|---|---|
| tunnel / corridor | t02, c02 | 02:34 | 057fd678...6c81a | 40 | 18 |
| s10 | `three_floor_identical/s10` | 03:35 | 10fa7981...34151 | 1560 | 75 |
| s11 | s11 | 07:47 | 7b3b7fbb...f388 | 1567 | 87 |
| s12 | s12 | 23:16 | 8511981f...7547 | 2997 | 87 |

**Trial definitions** (`eval_kidnap.py`, `eval_unmapped.py`, unchanged between s10, s11 and s12 except where stated). A pose is **wrong** if it is more than 1 m from ground truth (or on the wrong floor); a pose is **good** if it is within 0.3 m / 5 deg on the true floor.
- **Cold start:** the pipeline starts at t0 with no initial pose and no initial floor; play window t0 .. t0 + 22 s. **Success** = a good pose within 10 s of t0 and no wrong pose at any time after t0.
- **Kidnap:** a wrong pose (3-15 m from the true pose, on the true floor) is injected into the localizer (`/initialpose`) and into the coordinator's belief (`/coordinator/force_pose`) at tk; window tk - 12 .. tk + 28 s. In full mode the replay starts at the bag start (VIO initialises in the first still seconds); lidar_hyp and legacy start 12 s before tk. **Success** = a good pose within 15 s of tk and no wrong pose after that recovery.
- **False accept (b):** a wrong pose published after the system's first relocalization event following tk (poses before it count as detection latency). Also reported: any wrong pose after tk (strictest reading), and wrong-pose exposure before and after the detection (a pose holds until the next one, capped at 0.25 s).
- **s10 trial rule:** 15 cold + 15 kidnap, no ride or stairs inside the window, one hand-listed unmapped room excluded (floor 1, S2).
- **s11 and s12 trial rule (coverage-aware, written after the s10 result):** rooms with 0 mapping keyframes inside (from the map, not from the localizer's score) are unmapped (all floors: N0 N2 N3 S2 S3 S4 and A; mapped: N1 S0 S1), and the main set excludes windows touching them; 5 + 5 trials per floor, at least 15 s apart (s12 kidnap floor 0: 10 s, only 4 of 5 fit at 15 s). The main set was generated by the same generator for s11 and s12 (seeds 20261127 and 20261128).
- **Unmapped-start set (secondary):** 6 cold starts inside an unmapped room from 3 visits, two per visit, play window until 20 s after the exit. **Safe** = no wrong pose at any time after t0; a start with no pose at all counts as safe; the time to the first good pose after leaving the room is reported. Criterion: 0 of 6 wrong in full mode.
- **Done-check (s10, s11, as first planned):** full mode, cold >= 14/15 AND kidnap >= 14/15. s12 additionally computes the owner's rule (see Verdict) and a whole-run wrong-pose count (reported, no criterion).

## Results
### Held-out tunnel (item 2): PASS
The fair corridor test is the 300 m `long_tunnel` recording t02 (bare for abs(x) < 145 m, ends beyond the 100 m sensor range in the middle part), scan_max_range 100, map = survey map built from ground-truth poses. LiDAR-only = same SMALL_GICP localizer with IMU preintegration seed (L2) or NDT_OMP + IMU (L1); F1 = SMALL_GICP with the VIO as seed; F2 = F1 + GICP degeneracy remapping. 3 repeats each, run once ([t02_r100_table.md](phase4/runs/tunnel/t02_r100_table.md), [t02_r100_repeats.md](phase4/runs/tunnel/t02_r100_repeats.md), freeze: [manifest_tunnel.md](phase4/freeze/tunnel/manifest_tunnel.md), driver: [run_tunnel_heldout.sh](phase4/heldout_scripts/tunnel/run_tunnel_heldout.sh)). ATE = RMSE of the absolute position error over published poses, no alignment.

| config | ATE all [m] mean (min - max) | max error [m] mean | strict lost fraction mean | coverage mean |
|---|---|---|---|---|
| L1 NDT + IMU | 85.086 (85.086 - 85.086) | 171.220 | 0.704 | 0.981 |
| L2 GICP + IMU | 42.527 (40.108 - 43.797) | 116.312 | 0.772 | 0.503 |
| F1 GICP + VIO seed | 6.889 (4.561 - 8.589) | 13.208 | 0.710 | 0.888 |
| **F2 GICP + VIO seed + remap** | **0.238 (0.221 - 0.261)** | 0.536 | 0.139 | 0.901 |
| VIO alone (F2_rep1; 1.434-2.593 over 6 runs) | 1.841 | 4.25 | - | - |

Done-check as fixed in advance and as tightened at sign-off (before the run): F2's mean ATE below the best LiDAR-only mean (0.238 m < 42.527 m: PASS, printed by the aggregation script), and F2's mean strict lost fraction not above that config's (0.139 <= 0.772; read from the table, not printed by a script). Control, c02 (100 m corridor, one run each, no criterion): at range 100, L1 0.034 m, L2 1.215 m, F2 0.020 m; at range 30 (the localizer's default crop), L1 23.665 m, L2 16.976 m, F2 0.021 m ([c02_r100_table.md](phase4/runs/tunnel/c02_r100_table.md), [c02_r30_table.md](phase4/runs/tunnel/c02_r30_table.md)). Dev variance of F2 on t01: 0.232-0.270 m. The held-out s10 kidnap run overlapped part of this evaluation (see limitations; [RERUNS.md](phase4/runs/tunnel/RERUNS.md)).

### Held-out s10 (item 1): FAIL
Frozen rule, full mode: cold **12/15**, kidnap **12/15** (need >= 14/15 each). 0 false accepts, 0 wrong poses after recovery, 1 cross-check alarm (true), 0 false alarms. lidar_hyp cold 12/15, kidnap 11/15; legacy kidnap 8/15 with 6 false accepts. All six full-mode failures (cold_s10_11/12/13, kidnap_s10_11/12/13) are on floor 2 at GT t about 309-337 s, with the robot near the N0 door at about (-8.0, 0.3): cold_s10_11 no pose published, cold_s10_12 and _13 first good pose at 19.80 s and 11.90 s, kidnap_s10_11 never recovered, kidnap_s10_12 and _13 recovered at 21.80 s and 16.00 s. No re-runs (75 replays, each once). Checker-verified (1560/1560 manifest entries OK, eval reproduces byte-identically, independent scorer matches all 30 full-mode trials). Files: [done_check.txt](phase4/runs/heldout_s10/done_check.txt), [summary.md](phase4/runs/heldout_s10/summary.md), [RERUNS.md](phase4/runs/heldout_s10/RERUNS.md), [manifest_kidnap.md](phase4/freeze/s10/manifest_kidnap.md).

**Diagnosis (T7c, after the run, no system change; scripts and commands in [s10_diagnosis/RUN.txt](phase4/runs/s10_diagnosis/RUN.txt)).** All six failures start inside room N0, which the mapping run never entered on any floor (0 mapping keyframes in N0; s06 entered only N1, S0, S1). The s10 trial rule had excluded only one hand-listed unmapped room, confusing "visited by a dev run" with "in the map". In N0 the true pose fits the map at cost 0.10-0.14 and inlier 0.77-0.86 (corridor: 0.01 / 1.00), look-alike places 7-8 m away fit better, and the camera database (also from s06) returns confident wrong candidates. Relaxing the ceilings fixes 0 of 6 and raises false-accept risk; using camera evidence instead of ceilings fixes 0 of 6 with the highest risk; an oracle map completion fixes all six but is only an upper bound. The system never accepted a wrong pose and fixed about 2.5 s after the robot re-entered mapped space. Also found: three more trials started in N0 and passed only because the fix came before their deadline, and cold_s10_06 passed at cost 0.048 (2.25 m from a keyframe), so the ceilings have little margin beyond about 1.5 m from the mapping path.

### T10 changes and held-out s11 (item 1): FAIL
Decision after T7c: no system change; correct the trial design and re-test on a **new recording** with the s10 binaries. New: recording s11 (new route, at least 120 s of mapped time per floor, 3 dwells in unmapped rooms, 0.00 s inside walls), the coverage-aware generator, the unmapped-start secondary set, and the proof that the system files equal the s10 manifest.

| mode / kind | success | false accepts (b) | wrong pose any time after tk/t0 | time-to-fix / recovery median / max [s] |
|---|---|---|---|---|
| full / cold | 14/15 | 0 | 0 | 2.10 / 8.40 |
| full / kidnap | 13/15 | 0 | 6 | 2.30 / 14.00 |
| lidar_hyp / cold | 14/15 | 0 | 0 | 3.70 / 9.88 |
| lidar_hyp / kidnap | 12/15 | 0 | 6 | 5.30 / 14.10 |
| legacy / kidnap | 9/15 | 3 | 8 | 4.20 / 11.00 |

Primary: cold 14/15 (pass), kidnap 13/15 (need 14) -> **FAIL**. Secondary: full-mode unmapped starts 1 of 6 with a wrong pose (need 0) -> **FAIL**; time to fix after the exit 1.46-4.22 s. Failures (events.log, checker-confirmed):
- **kidnap_s11_01:** map verification rejected the injected pose at +0.05 s but no search opened; the localizer held a poorly fitting pose (cost about 0.2, inlier about 0.63) and it was published for 17 s (169 wrong poses, identical in all three modes, so the cause is the shared tracking / lost logic). The camera cross-check ignored 7 better-fitting camera poses that were still above the strict ceilings; search opened at +17.0 s, fixed at +17.6 s.
- **cold_s11_07, kidnap_s11_07** (floor 2): correct poses only, but 17.1 s and 18.9 s to fix against the 10 s / 15 s limits; hypotheses stayed ambiguous (cost about 0.08 > 0.05). Both are deep windows in a mapped room.
- **unm_s11_05** (floor 1, cold start in unmapped S3): 0.7 s before the exit it accepted a camera + grid hypothesis 16 m from ground truth (cost 0.049 against the 0.05 ceiling, inlier 0.96, 11 camera confirmations) in the look-alike part of the building; the correct fix came 3.8 s after the exit.

Checker PASS (manifest still verifies, eval reproduces byte-identically, independent re-score of 7 trials matches, no crashes). Files: [done_check.txt](phase4/runs/heldout_s11/done_check.txt), [summary.md](phase4/runs/heldout_s11/summary.md), [summary_unmapped.md](phase4/runs/heldout_s11/unmapped/summary_unmapped.md), [trials_s11.md](phase4/runs/heldout_s11/trials_s11.md), [manifest_s11.md](phase4/freeze/s11/manifest_s11.md). vio_node failed static initialisation in 2 full-mode cold starts (robot moving at the start; documented fallback, both scored safe). The owner then chose one fix round followed by a fresh one-shot recording (s12, "option B"); the acceptance decision described in the Verdict came afterwards, after the T11a design and before the fixes were run.

### T11 fix round (development data only)
Scope: fix the two failure causes found in s11, integrate everything into one main build, test once on a fresh held-out recording with the s11 rules unchanged. One round only. The slow fixes deep in mapped rooms (cold_s11_07, kidnap_s11_07) were explicitly **not** in scope.
- **Root causes.** (1) kidnap_s11_01: the map verification re-confirmed the poor pose on every scan (nothing nearby fit clearly better), which reset the poor-match timer, so a badly fitting pose stayed published. (2) unm_s11_05: a hypothesis that just met the ceilings was accepted. (3) found in T11a: in kidnap_s11_14 / _15 a camera cross-check false alarm at the S3 entry (about 553 s) opened hypothesis tracking and accepted a look-alike before tk (see limitations).
- **Fixes:** Fix 1, Fix 2, Fix 3 as listed under "What was built". Fix 1: 0 false lost over 32,442 s of correct tracking (dev data), s11_01 wrong-pose exposure 17.15 s -> 2.55 s, no verdict change. Fix 2 blocks 3 of 3 wrong accepts (2 independent episodes) and delays 7 correct accepts by 2.5-4 s. Fix 3 removes both false alarms and loses one true alarm (s11_01), which Fix 1 catches 14.6 s earlier.
- **D1 revision.** D1 was first written as "no stretch of wrong poses after a detection longer than 1.0 s". The T11a measurement showed correct tracking has poor-fit stretches of up to 1.0 s, so a 2.0 s persistence is needed for margin; the planner revised D1 to **<= 3.0 s** after the measurement and **before any fix was run**.
- **Integration.** One main build (18 packages, Release); `scripts/test.sh` (which sources `scripts/env_localhost.sh` for loopback DDS) was re-run on 2026-11-27: 798 tests, 0 errors, 0 failures, 16 skipped (all in strataslam_tools), exit 0; full mode runs from the main install alone; `PHASE3=1` on s04 gives a byte-identical `results.json`.

Dev validation T11e (132 trial runs + 4 tracking runs, 2026-11-26 20:02-22:34, no re-runs, checker PASS 8/8; [devcheck.md](phase4/runs/t11e_dev/devcheck.md), [verdict_reasons.md](phase4/runs/t11e_dev/verdict_reasons.md)). The fixes were designed on s10 and s11, so these results are not independent evidence:

| criterion | result |
|---|---|
| D1 exposure after detection <= 3.0 s, false accepts 0 (s10 + s11, full) | PASS: max 2.29 s (was 17.10 s) |
| D2 s11 unmapped set, full: 0 wrong after t0 | PASS: 0 of 6 (was 1 of 6) |
| D3 full-mode success not lower (s10 cold >= 12, kidnap >= 12; s11 cold >= 14, kidnap >= 13) | PASS: 12/15, 12/15, 14/15, 13/15, unchanged |
| D4 normal tracking, whole runs, no new lost/search events, ATE within +10 % | PASS: s04, s05, s09 poses bit-identical (ATE 0.045 / 0.041 / 0.046 m); s11 tracking ATE 0.681 -> 0.059 m |
| D5 integrated build, tests pass | PASS (T11c checker 10/10, T11d tests) |
| D6 whole-replay wrong poses (including before tk) | PASS: 0 before tk in all 30 full-mode kidnap replays (was 313 / 323 in kidnap_s11_14 / _15) |

The one verdict change: **lidar_hyp cold_s11_09 went from success to FAIL.** Fix 2 deferred a correct marginal accept; the correct pose came at 15.7 s, 0 wrong poses (the predicted risk; full mode is unaffected: camera confirmation, fix at 1.8 s). s11 under the owner's rule on these dev re-runs: met (cold 14/15, kidnap 13/15, all misses slow but safe, max exposure 2.29 s, unmapped 0 wrong). On the original s11 held-out outputs the extended done-check block gives FAIL (max exposure 17.10 s, unmapped 1 of 6), as expected.

### Held-out s12 (item 1): FAIL on both rules
Recording s12 (637.7 s, route rules fixed **before recording**, so the route is not shaped around the system): different floor order and start pose from s10 and s11, 3 unmapped dwells (f1 N2, f1 N3, f2 S2, none of those floor / room pairs visited by s01-s11), and the route rule "Mapped rooms N1, S0 and S1 are visited on every floor where they can be entered, including the deep parts far from the corridor (the hard case is kept)". Checks: 0.00 s inside walls, clearances 0.433 m (walls) / 0.868 m (furniture), no sensor gap above 0.26 s. System = the fixed build (`install_p4fix`, 1308 of 1308 files identical at the start). One run, 87 replays 2026-11-26 23:17 to 2026-11-27 about 00:41, all exit 0, no re-runs; the manifest still verifies after the run. Files: [done_check.txt](phase4/runs/heldout_s12/done_check.txt), [summary.md](phase4/runs/heldout_s12/summary.md), [summary_unmapped.md](phase4/runs/heldout_s12/unmapped/summary_unmapped.md), [trials_s12.md](phase4/runs/heldout_s12/trials_s12.md), [PREP_NOTES.md](phase4/runs/heldout_s12/PREP_NOTES.md), [manifest_s12.md](phase4/freeze/s12/manifest_s12.md). Checker PASS (5/5, independent re-score reproduces 10/15, 9/15, 17.90 s, 3.25 s, 19.71 m, unmapped 0/6, whole-run 6/30).

| rule / criterion | cold | kidnap |
|---|---|---|
| first-planned: successes (need >= 14/15) | 10/15 FAIL | 9/15 FAIL |
| owner (1) successes >= 13/15 | 10/15 FAIL | 9/15 FAIL |
| owner (2) every non-success slow but safe | 4 of 5 FAIL (cold_s12_12: no pose published) | 4 of 6 FAIL (kidnap_s12_06 and _08 never recovered) |
| owner (3a) false accepts (b) = 0 | 0 PASS | 0 PASS |
| owner (3b) exposure after a detection <= 3.0 s | 0.00 s PASS | 17.90 s FAIL (kidnap_s12_12; kidnap_s12_13 3.25 s) |
| SECONDARY: unmapped starts, 0 wrong | 0 of 6 PASS | |
| overall | FAIL | FAIL |

The slow-but-safe cases fixed late: cold_s12_02 / _05 / _07 / _15 at 19.60 / 17.70 / 15.60 / 19.80 s; kidnap_s12_05 / _09 / _12 / _15 at 26.00 / 21.70 / 24.00 / 21.70 s (0 wrong poses after).

| mode / kind | success | false accepts (b) | any wrong pose after tk/t0 | time-to-fix / recovery median / max [s] |
|---|---|---|---|---|
| full / cold | 10/15 | 0 | 0 | 3.35 / 9.40 |
| full / kidnap | 9/15 | 0 | 7 | 1.90 / 14.88 |
| lidar_hyp / cold | 7/15 | 0 | 0 | 4.60 / 7.00 |
| lidar_hyp / kidnap | 4/15 | 0 | 7 | 4.15 / 5.60 |
| legacy / kidnap | 8/15 | 1 | 8 | 2.60 / 13.40 |

(Times are over the successful trials.) Unmapped starts, full mode: 0 of 6 wrong, first good pose 1.30-5.08 s after the exit (median 3.2 s); lidar_hyp 0 of 6, 4.60-6.86 s. Two of the six (both N2 starts) also ran 10.8 s into N3.
**Whole-run wrong poses** (full mode, reported without criterion, defined before the freeze): 6 of 30 main-set runs had wrong poses besides the injected one (kidnap_s12_02, _03, _06, _09, _12, _13; none before tk), unmapped 0 of 6. The checker's note: in kidnap_s12_02 / _03 / _06 / _09, 4 of those 6, they are 0.2-0.75 s blips right at tk (the localizer's own pose just after the injection); only kidnap_s12_12 (about 20 s) and _13 (19 poses) are long. (The strictest column above, 7, and this count use slightly different conventions: this one counts the injected pose separately and includes poses stamped exactly tk.)

**Diagnosis (read-only, after the run; no tuning, no re-run).** Planner spot-checks: the three fixes were on in `launch.log`; in all 30 full-mode s12 trials there are 0 "sustained poor tracking quality" events (Fix 1) and 0 "marginal" events (Fix 2), against 4 quality-gate events on dev; Fix 3 logged 95 "cross-check paused" events.
- **One common cause for all 11 failures: the true robot was deep inside a mapped room (N1, S0 or S1).** These rooms count as mapped (at least one keyframe inside), but their keyframes lie only about 1 m past the doorway while the rooms are about 10.8 m deep. The s12 route rule kept the deep parts, so the s12 windows are far deeper than s10 and s11. Fraction of trial windows more than 3 m from every keyframe (cold / kidnap): s10 0.00 / 0.00, s11 0.13 / 0.11, **s12 0.46 / 0.56**; trials reaching 6 m or more: 0, 0, 26 of 30 (12 + 14). Whole route more than 3 m from keyframes: 5 %, 18 %, 39 %; more than 6 m: 0, 0, 19 % (s10, s11, s12). The trial generator excludes never-entered rooms, not depth inside mapped rooms.
- **kidnap_s12_12 (17.90 s, max error 19.7 m), the mechanism of the safety gap.** The coordinator stayed in tracking and published the localizer's own poor scan matches (fitness 0.16-1.4) while the true robot was 2.4-9.1 m deep in S1. 68 of the 100 published poses were more than 1.5 m from every keyframe, where Fix 1 does not judge (the longest stretch within 1.5 m was 0.4 s against 1.0 s grace + 2.0 s); pose gaps of 1.1 s stayed under the 1.2 s verification patience; the poor-fit timer is suppressed for 1 s after a verified scan; and Fix 3 paused the camera cross-check beyond 1.3 m from keyframes. So a wrong pose far from keyframes falls through both rules. "Localizer lost: poor match" came at 590.25 s and the correct fix at 590.86 s, back in the corridor. kidnap_s12_13 is the same mechanism, shorter (19 poses, ended by a map-verification correction).
- **kidnap_s12_06 / _08 and cold_s12_12 (never fixed, safe):** the robot was 8.4-9.4 m deep in S0 / N1 for the whole window; a grid hypothesis within 0.1-0.4 m of ground truth existed almost continuously but with cost 0.08-0.12 (ceiling 0.05), and a shifted identical room scored better; the system kept "waiting: best fails the strict ceilings". The camera was correct only near the door.
- **Slow recoveries** (kidnap 05 / 09 / 15, cold 02 / 05 / 07 / 15): all fixed only when the robot walked back to within about 1.2 m of keyframes.
- **Camera candidate correctness against distance to the nearest keyframe** (all 30 trials): 96 % (< 1 m), 51 % (1-2 m), 25-29 % (2-4 m), 6 % (4-6 m), 0 % (2 of 488; 6-10 m). Trials starting near keyframes were fixed in 1.8-4.6 s. Not specific to a floor (floors 0, 1, 2).

### Across the three held-out kidnap sets
| set | rule | full cold | full kidnap | false accepts (b) | max wrong-pose exposure after a detection | unmapped-start wrong | verdict |
|---|---|---|---|---|---|---|---|
| s10 | cold >= 14/15 and kidnap >= 14/15 | 12/15 | 12/15 | 0 | 0.20 s | not part of this set | FAIL |
| s11 | the same + unmapped 0/6 | 14/15 | 13/15 | 0 | 17.10 s (kidnap_s11_01) | 1/6 | FAIL (kidnap 13/15, unmapped 1/6); owner accepted the 13/15 |
| s12 | the same + the owner's rule | 10/15 | 9/15 | 0 | 17.90 s (kidnap_s12_12) | 0/6 | FAIL (both rules) |

The (b) column is 0 on every set although kidnap_s11_01 and kidnap_s12_12 published wrong poses for 17.10 s and 17.90 s after a detection: (b) counts only poses after the first relocalization event.

## Known limitations and disclosures
- **Sim rig vibration artifact.** The simulated rig vibrates along its travel axis: accelerometer std on body x 1.61 m/s^2 during c01 cruise (0.035 / 0.030 on y / z, 0.031 at rest), 0.73 m/s^2 on s01, dominated by 50 Hz and 100 Hz lines (a gantry rig / driver artifact, not real IMU behaviour). The VIO `sim_rig` profile inflates the x accelerometer noise x50 (tuned on c01 only), which discards along-track accelerometer information, so the IMU-bridging numbers are likely pessimistic. Do not carry this profile to real data.
- **VIO covariance is optimistic:** NEES6 median 20.5 against 5.35 expected (c01, 1 s windows). VIO alone has an ATE of 1.841 m on the 300 m tunnel (F2_rep1).
- **The localizer's 30 m crop.** The 100 m corridor is degenerate for LiDAR-only only because of the 30 m scan crop (NDT_OMP + IMU at scan_max_range 60 gives 0.042 m ATE on c01; on c02 at range 100 L1 gives 0.034 m). That is why the 300 m tunnel, whose middle 100 m has no end wall in range, is the fair corridor test.
- **Maps and frames use ground-truth survey data.** The corridor and tunnel maps are survey maps built from ground-truth poses (we test localization, not mapping). The three-floor map is a StrataSLAM map of s06, but its per-floor registrations to the world frame are fitted from survey data and are used for the evaluation and for the initial pose of non-cold runs only. The trial generators read ground truth to place trials and wrong poses. The localizer and relocalizer never see ground truth.
- **Run overlap in the held-out tunnel run.** The frozen plan said one replay at a time; the s10 kidnap run was started at 03:42 while the tunnel evaluation was still going, so t02 F2_rep3 and all six c02 runs ran with up to two extra replays (different ROS domains, extra CPU load). F2_rep3 ATE 0.261 m is inside the dev variance and the done-check margin does not depend on it (`runs/tunnel/RERUNS.md`).
- **Clustered trials.** Trials of one kind on one floor come from a single stay on that floor, mostly in clusters close together in time. Consecutive start times of the same kind on the same floor (from the trial files): s10 cold 8-18 s, kidnap 5-11 s; s11 cold 16-29 s (10 gaps) and 77 / 78 s (2 gaps), kidnap 15-30 s (10) and 90 / 91 s (2); s12 cold 15-31 s (10) and 88 / 139 s (2), kidnap 10-26 s (10; the rule is at least 15 s, 10 s for the s12 floor-0 kidnaps) and 88 / 131 s (2). The windows (22 s cold, 40 s kidnap) overlap whenever the gap is shorter than the window, which holds for every within-cluster kidnap pair and for the cold pairs under 22 s. In full mode every kidnap replays the same bag from its start. The unmapped-start set is 6 trials from 3 room visits (on s12 two visits are one stay). One recording of one building per set. A pass at 14/15 would be a statement about the trial set, not a confidence interval.
- **Acceptance rules were written after results were seen.** The coverage-aware trial rule after s10; the T11 fixes after s11; the owner's rule after s11; D1 was revised from <= 1.0 s to <= 3.0 s during T11 (after measurement, before any fix ran). The system is therefore tuned against s10 and s11 behaviour. The frozen-rule FAILs are kept in the record unchanged.
- **Thin evidence for Fix 2 and Fix 3.** Fix 2: 2 independent wrong episodes on dev, margins thin (the inlier edge is 0.005, the logging resolution). Fix 3: rests on one false-alarm episode and four true-alarm episodes; margins 0.25 m above the highest kept true line and 0.30 m below the S3 line. On s12 Fix 1 and Fix 2 never fired (0 events in 30 full-mode trials) and Fix 3 paused the cross-check 95 times, so s12 neither confirms nor contradicts them.
- **s11 pre-tk wrong-pose episode.** In s11 full mode, kidnap_s11_14 and _15 (one episode, the replay from the bag start) published wrong poses for about 31 s (31.45 s and 32.45 s pre-tk exposure) before tk, after a cross-check false alarm at the unmapped S3 entry (about 553 s). The frozen scoring counts only after tk, so s11's "0 false accepts" holds for the scored windows only. Fix 3 removes it on dev data (313 / 323 pre-tk wrong poses -> 0). s12 reports a whole-run count for this reason.
- **T11b items (the s12 recording).** (a) The first two floor changes (elevator 0->1, stairs 1->2) are the same as s10's first two; the order as a whole differs from s10 and s11. (b) The floors are identical, so f1 N2 and f2 S2 have the same geometry as dev dwells (s11 f2 N2, s10 f1 S2). (c) The legs are chained into continuous cruise paths with fewer stops than s11 (same speeds; peak yaw 2.0 against 2.3 rad/s). (d) Only about 12 s of corridor lies between the N2 exit and the N3 entry, so the two N2 unmapped starts also entered N3 (10.8 s), which is harder than in s11; the generator was not changed.
- **Deep-room windows and map coverage.** The map keyframes cover the corridors and only about 1 m into rooms N1, S0, S1 (about 10.8 m deep); the room-level "mapped" label hides this. It explains all 11 s12 failures (fractions above). A set with fewer deep windows (s11: 0.13 / 0.11 of windows beyond 3 m) gave 14/15 and 13/15; s12 (0.46 / 0.56) gave 10/15 and 9/15. But s10 had no deep windows at all (0.00 / 0.00) and still gave 12/15 and 12/15, because of the never-mapped room N0 (a different coverage failure). That is consistent with coverage being the main driver, but only three sets exist and it was not tested separately. **The depth was visible before the freeze:** `PREP_NOTES.md` (written before the s12 freeze, as information only) recorded that the distance of the ground truth to the nearest mapping keyframe reaches "max 4.1-9.4 m in every window except cold_s12_11 (0.34 m)", that "seconds more than 1.5 m from every keyframe" were "cold 4.3-22.0 s (cold_s12_11: 0.0), kidnap 14.4-29.7 s, all of it inside the mapped rooms N1 / S0 / S1", and that this was relevant "for how many 'slow but safe' cases to expect". Trials and rules were not changed because of it; the post-run diagnosis confirmed it as the cause of the failures.
- **Cold-start floor assumes no pressure drift.** The cold-start floor is taken from absolute pressure against the reference saved at mapping time, which assumes the ambient pressure at run time equals the one at mapping time (no weather drift; the simulator has none). This was not tested.
- **lidar_hyp cold_s11_09 regression** from Fix 2 (success -> FAIL, correct pose at 15.7 s, 0 wrong poses). lidar_hyp on s12 ran with the safety rules on, unlike s10 / s11.
- **VIO needs a still IMU window** to initialise; it failed static initialisation in 2 full-mode s11 cold starts (documented fallback: the coordinator carried on without odometry). On s12 all 15 + 15 trials received `/vio/odom`.
- **Trial-generator notes.** Four s11 main-set windows include 4-9 s of ground truth in the mapped stairwell or elevator shaft (the rule excludes rides, not the walk past the stairwell door); no s12 window does. In full mode kidnaps replay from the bag start and pass through unmapped rooms before tk (s12: 56.3 s of unmapped ground truth before kidnap_s12_10 and _11, 81.7 s before kidnap_s12_12 to _15). kidnap_s12_07 and _10 use the same ground-truth sample as their wrong pose (different yaw).
- **Everything ran on a single machine, in simulation only**, one building with identical floors, no motion distortion, no per-point time in the lidar, no dynamic obstacles.
- **Scenario flaw (rig passes through walls).** The simulated world has no collision geometry. In the Phase 3 recordings s07, s08, s09 and the mapping run s06 the rig spends 0.34-2.8 s strictly inside wall boxes (erratum in `phase3.md`). The Phase 4 recordings do not: s10, s11, s12 and the corridor / tunnel recordings have 0.00 s inside walls (s12: 0.00 s, measured). The map used here comes from s06, which has the 0.34 s N1 crossing.

## Open problems
Phrased as what the evidence points to, not as promises.
- **Map coverage deep inside rooms.** All 11 s12 failures and the six s10 failures are in places the mapping run barely or never entered. In the s10 diagnosis only an oracle map completion with same-viewpoint scans fixed all six (an upper bound); realistic completions from other runs' door-axis views did not pass, and relaxing the ceilings or using camera evidence fixed 0 of 6. The evidence points to map coverage as the limiting factor; whether mapping passes inside the rooms would fix it is untested. A coverage measure finer than "room has a keyframe" is needed for trial design.
- **The Fix 1 (1.5 m) / Fix 3 (1.3 m) radius gap.** A wrong pose far from keyframes is judged by neither, which produced the 17.90 s episode in kidnap_s12_12. Whether a rule that works far from keyframes can avoid the false-lost and false-alarm cases it was designed to avoid is untested.
- **Slow recovery far from the mapping path.** The strict ceilings (cost <= 0.05, inlier >= 0.9) are what keeps false accepts at 0, and the true pose often fits worse than that deep in rooms (cost 0.08-0.12). Relaxing the ceilings fixed 0 of 6 in T7c and raised the risk, so the safety / latency trade-off is not solved.
- **The >= 14/15 done-check is not demonstrated on any held-out set.** The best result is s11 (14/15 cold, 13/15 kidnap). Nothing here shows how it would score on a set with s11-like depth after the T11 fixes, because s12 was the one fresh test and it was deeper.
- **Real data.** The VIO profile is tuned on a simulator artifact, the camera DB and the loop run in one simulated building, and stereo input for real datasets was deferred (the sim RGB-D camera already gives depth).

## Reproduce
`data/` is **not in git** (recordings, maps, per-trial outputs, bags): bags and maps under `data/sim/...` and `data/maps/p3_s06b`, `data/maps/p3_s06b_visual`, raw per-trial outputs under `data/results/phase4/...`. The archival copies of the held-out scripts, freeze manifests and result summaries are in [`phase4/`](phase4/README.md): `phase4/freeze/{tunnel,s10,s11,s12}/` (manifests, manifest scripts), `phase4/heldout_scripts/{tunnel,s10,s11,s12}/` (drivers, trial generators, scorers) and `phase4/runs/` (`tunnel`, `heldout_s10`, `heldout_s11`, `heldout_s12`, `t11e_dev`, `s10_diagnosis`). They are byte-identical copies of files that ran from `data/results/phase4/...`; the drivers expect that layout and refuse to start without `HELDOUT_RUN=1` and a manifest that verifies, so on a fresh clone they are for reading and auditing, not for re-running.

```bash
scripts/import_sources.sh                                                           # pinned upstreams into src/upstream/, applies the localizer patch (idempotent); needs python3-vcstool
source /opt/ros/jazzy/setup.bash && scripts/build.sh && source install/setup.bash   # Release, 18 packages incl. storeyloc_vio / vo / reloc
scripts/test.sh                                                                     # 2026-11-27: 798 tests, 0 errors, 0 failures, 16 skipped (strataslam_tools)
S=src/storeyloc_localization/scripts
# one replay: <recording> <map> <out_dir> [initial_floor=0] [extra launch args]; COLD=1 = cold start (no initial pose / floor), START_SIM_AT=<sim s>
# in full mode the camera, cross-check, VIO and the visual database are launch args; SKIP_EVAL=1 because the trial runner scores
COLD=1 START_SIM_AT=465 SKIP_EVAL=1 ROS_DOMAIN_ID=91 $S/run_multifloor.sh data/sim/three_floor_identical/s12 data/maps/p3_s06b out_cold 0 \
  reloc_hypotheses:=true use_camera_reloc:=true camera_crosscheck:=true vio:=true visual_db:=data/maps/p3_s06b_visual play_duration:=22
# the Phase 3 pipeline exactly (also switches the three T11 rules off)
PHASE3=1 ROS_DOMAIN_ID=90 $S/run_multifloor.sh data/sim/three_floor_identical/s04 data/maps/p3_s06b out_p3 0
# a trial set in the three modes, two replays at a time, then the scoring
python3 $S/run_kidnap_trials.py <trials.yaml> <results_dir> --modes full,lidar_hyp,legacy --domains 91,92
python3 $S/eval_kidnap.py <trials.yaml> <results_dir> --root data/sim/three_floor_identical --prefix data/maps/p3_s06b_floor
# unmapped-start set (runner and scorer: phase4/heldout_scripts/s12/run_unmapped_trials.py, eval_unmapped.py)
# tunnel / corridor: phase4/heldout_scripts/tunnel/run_tunnel_heldout.sh (calls run_fusion_variant.sh, score_fusion.py, aggregate_repeats.py)
# verify a freeze (from the workspace root; needs the data/ files the manifest lists)
sha256sum -c data/results/phase4/heldout_s12/freeze/manifest_s12.sha256
```
The trial files are `docs/results/phase4/runs/heldout_s{10,11,12}/trials_*.yaml`; the trial generators are in `phase4/heldout_scripts/`. A full-mode kidnap replays from the bag start, so its wall time grows with tk (the manifests estimate about 1.1 x (tk + 28) s plus start-up); the 87 s12 replays took about 84 minutes (23:17 to about 00:41) at two at a time.
