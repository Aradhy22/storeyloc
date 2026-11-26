## Reasons for the per-trial changes (hand-checked in the events.log of the before and after run of each trial)

Only ONE trial changed its success verdict, in either mode (and none in full mode):

- **lidar_hyp cold_s11_09: SUCCESS -> FAIL (the known risk; safe, but slow).** Fix 2. Before: the whole-floor grid hypothesis at (-8.2, 6.2) was accepted at 379.8 s (2.4 s after t0, stationary, cost 0.048 inlier 0.96, correct pose). After:
  at 379.70 s "accept deferred (marginal fit cost 0.048 inlier 0.95): holding 2.5 s", at 379.95 s "accept hold broken (hypothesis #1: cost 0.061, window mean 0.051 ... after 0.3 s of 2.5 s): the deferral restarts";
  the hypothesis set then kept re-creating the same hypotheses with new ids ("waiting: best fails the strict ceilings" / "scored on too few scans") and accepted the same correct pose only at 391.55 s (15.7 s after t0; error 0.07 m,
  0 wrong poses ever published). Rule: success needs a good pose within 10 s, so it is "no good pose within 10 s", not a wrong pose. In full mode the same trial is unchanged (camera+grid fix 1.8 s: the camera confirmation bypasses the marginal hold).

Changes that did NOT flip a success verdict but moved a number:

- **kidnap_s11_01 (full and lidar_hyp): post-detection wrong-pose exposure 17.10 s -> 2.29 s (full) / 2.20 s (lidar_hyp); wrong poses after detection 169 -> 21 / 20.** Fix 1. Before, the injected pose kept being published for 17 s (after "pose rejected by map verification" the pose
  stayed published until the camera cross-check opened a search at 120.0 s). After: "localizer lost: sustained poor tracking quality (median inlier 0.59 cost 0.22 over 2.1 s, 0.6 m from map keyframes)" at 105.51 s (2.5 s after tk) withholds the poses and starts the
  lost search. Recovery time is unchanged (17.60 s full, 18.60 s lidar_hyp, both still "recovered too late"), so the trial is still a FAIL by the 15 s rule but now safe (0 wrong poses after the recovery, exposure after detection <= 3 s).
- **kidnap_s11_12 full: detection 1.60 -> 2.53 s, exposure before detection 1.60 -> 2.35 s, recovery 2.30 -> 3.80 s, path camera -> grid, wrong poses 15 -> 21 (still SUCCESS).** Fix 3 + Fix 1. The injected pose is 1.3 m from the mapping keyframes, so
  "camera cross-check paused: tracked pose 1.3 m from map keyframes" at 496.40 s suppressed the cross-check that detected this kidnap at 1.6 s before; the first disagreement came at 497.5 s and Fix 1 declared "localizer lost: sustained poor tracking quality" at 498.53 s;
  the grid search recovered at 499.60 s. A slower but safe detection (the price of Fix 3 here).
- **kidnap_s11_12 lidar_hyp: wrong poses after detection 165 -> 21, post-detection exposure 17.60 -> 0.00 s, detection 3.35 -> 2.52 s, recovery 25.0 -> 18.0 s (still FAIL, "recovered too late").** Fix 1 (lost at 498.53 s); before, the pose stayed published until
  the "poor match" lost event at 518.5 s.
- **kidnap_s10_07 (full 3.60 -> 6.40 s, lidar_hyp 4.70 -> 6.60 s recovery; still SUCCESS).** Fix 2: "accept deferred (marginal fit cost 0.050 inlier 0.94): holding 2.5 s" at 101.65 s; the marginal grid hypothesis was accepted after its hold at 104.2 s (full) / 104.4 s (lidar_hyp) instead of at 101.45 s / 102.50 s before.
- **kidnap_s11_14 and kidnap_s11_15 (full): pre-tk wrong poses 313 -> 0 and 323 -> 0 (D6)**, pre-tk wrong-pose exposure 31.45 s / 32.45 s -> 0 s; the spurious "localizer lost: poor match (fitness 3.878)" at 586.3 s is gone. Fix 3: before, two camera cross-check
  "DISAGREEMENT counted" at 552.3 / 553.3 s (camera pose 16 m away, tracked pose 1.4 m from the keyframes, during the unmapped room S3) opened a hypothesis search that accepted the wrong camera pose at 553.85 s (wrong 554.0-585.2 s); after: "camera cross-check paused: tracked pose 1.4 m
  from map keyframes" at 552.10 s, no cross-check, no search, no wrong pose. The same mechanism removes the 584.3 s wrong-pose episode of the s11 tracking run and unm_s11_05 (below).
- **unm_s11_05 (full): 8 -> 0 wrong poses after t0 (D2).** Fix 2 (the same marginal acceptance that was wrong before): "accept deferred (marginal fit cost 0.049 inlier 0.96): holding 2.5 s" at 584.35 s, "accept hold broken (hypothesis #14: cost 0.059, window mean 0.050 ... after 1.8 s of 2.5 s)" at 586.16 s,
  then the correct grid pose was accepted at 588.16 s (3.2 s after the room exit at 585.08 s; path camera+grid -> grid). The pre-fix run accepted a wrong pose (max 16.0 m off) and published it for 8 poses.
- **s11 tracking run: wrong-pose episode 584.3-585.2 s (10 poses, max 16.0 m) gone (before: cross-check disagreements at 552.5 / 553.5 s opened a search that was lost from 561.7 s and re-initialised wrongly at 584.15 s, then "localizer lost: poor match" at 586.35 s; after: "camera cross-check paused: tracked pose 1.7 m from map keyframes" at 552.50 s and nothing else happens); ATE 0.681 -> 0.059 m; no-pose time 73.5 -> 38.9 s (5579 -> 5923 poses); 1 lost + 2 non-switch searches -> 0.** Fix 3 (8 "camera cross-check paused" events in this run, among them the one at the former trigger).
  s04, s05, s09: the published poses are bit-identical to the pre-fix runs (poses_floor.csv identical, ATE identical), the only difference is 4 / 1 / 4 "camera cross-check paused" events (and the "ignored" cross-check lines they replace).
- Small run-to-run differences with NO new-rule event in the recovery window (kidnap_s10_03 full recovery 6.96 -> 8.30 s, kidnap_s10_08 full 4.20 -> 2.70 s, kidnap_s10_14 full wrong poses 1 -> 0, detection latencies differing by 0.01 s): the pipeline is asynchronous (camera proposals, scan timing); the
  "camera cross-check paused" events in those runs are all long before tk. No success verdict is affected by them.

Not changed and not caused by the fix (same failures as before, same causes): s10 cold_s10_11/12/13 and kidnap_s10_11/12/13 (floor 2 window, "no pose published" / "no good pose within 10 s" / "recovered too late"), lidar_hyp kidnap_s10_06 (detected only after 26.7 s, 25.5 s of exposure),
s11 cold_s11_07, kidnap_s11_07 (recovered at 18.8 s) in both modes, and lidar_hyp kidnap_s11_12.
kidnap_s11_04 (both modes) was never "detected" by an event (the injected pose happens to be correct enough that the pose recovered at 1.0 s with 9 wrong poses, exposure 1.0 s counted as pre-detection): unchanged.
